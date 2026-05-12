/**
 * AET Emergency Reverse System - Core Implementation
 * 
 * Platform-independent core algorithms for automatic emergency reverse
 * 
 * @file aet_core.c
 * @version 1.0.0
 */

#include "aet_core.h"
#include <math.h>
#include <string.h>
#include <stdio.h>
#include "hal/hal_interface.h"

// ==================== Internal State ====================

static bool g_initialized = false;
static aet_platform_t g_platform = PLATFORM_NVIDIA_ORIN;

// ==================== Initialization ====================

int aet_init(aet_platform_t platform)
{
    printf("[AET] Initializing AET system on platform: %d\n", platform);
    
    g_platform = platform;
    
    // Initialize HAL layer
    int ret = hal_ai_accelerator_init();
    if (ret != 0) {
        printf("[AET] ERROR: AI accelerator init failed\n");
        return -1;
    }
    
    ret = hal_can_init(0, 500000);  // CAN-FD 500kbps
    if (ret != 0) {
        printf("[AET] ERROR: CAN init failed\n");
        return -1;
    }
    
    ret = hal_ptp_sync();
    if (ret != 0) {
        printf("[AET] WARNING: PTP sync failed\n");
    }
    
    g_initialized = true;
    printf("[AET] AET system initialized successfully\n");
    return 0;
}

// ==================== TTC Calculation ====================

float aet_calc_ttc(float distance, float relative_speed)
{
    if (relative_speed <= 0.0f) {
        return 999.0f;  // Not approaching
    }
    
    return distance / relative_speed;
}

// ==================== Stopping Distance ====================

float aet_calc_stopping_distance(float speed, float deceleration, float reaction_time)
{
    // Distance during reaction time
    float reaction_distance = speed * reaction_time;
    
    // Braking distance: v² / (2 * a)
    float braking_distance = (speed * speed) / (2.0f * fabsf(deceleration));
    
    // Safety margin
    float safety_margin = 2.0f;
    
    return reaction_distance + braking_distance + safety_margin;
}

// ==================== AET Decision Logic ====================

static aet_decision_t evaluate_decision(
    const vehicle_state_t* vehicle,
    const sensor_data_t* sensors
) {
    // Convert speed to m/s
    float speed_ms = vehicle->speed;
    
    // Calculate TTC
    float front_obstacle_speed = 0.0f;  // Assume static obstacle
    float relative_speed = speed_ms - front_obstacle_speed;
    float ttc = aet_calc_ttc(sensors->front_clearance, relative_speed);
    
    // Condition 1: Forward collision risk
    if (ttc >= 1.5f) {
        return AET_DECISION_NONE;
    }
    
    // Condition 2: AEB cannot avoid collision
    float stopping_dist = aet_calc_stopping_distance(speed_ms, 8.0f, 0.3f);
    if (stopping_dist < sensors->front_clearance) {
        return AET_DECISION_AEB_ONLY;
    }
    
    // Condition 3: Check lateral escape possibility
    if (sensors->left_clearance > 2.5f || sensors->right_clearance > 2.5f) {
        return AET_DECISION_AES_LATERAL;
    }
    
    // Condition 4: Rear clearance sufficient
    if (sensors->rear_clearance < 5.0f) {
        // Cannot reverse, emergency stop
        return AET_DECISION_EMERGENCY_STOP;
    }
    
    // Condition 5: Rear vehicle TTC
    float rear_vehicle_speed = 15.0f;  // Assume 54 km/h
    float rear_relative_speed = rear_vehicle_speed - speed_ms;
    float ttc_rear = aet_calc_ttc(sensors->rear_clearance, rear_relative_speed);
    
    if (ttc_rear < 3.0f) {
        // Rear vehicle approaching too fast, emergency stop
        return AET_DECISION_EMERGENCY_STOP;
    }
    
    // Condition 6: Speed limit
    float speed_kmh = speed_ms * 3.6f;
    if (speed_kmh > 30.0f) {
        // Speed too high for AET
        return AET_DECISION_EMERGENCY_STOP;
    }
    
    // All conditions met - AET reverse!
    return AET_DECISION_AET_REVERSE;
}

// ==================== Trajectory Generation ====================

static void quintic_polynomial(
    float t, float T,
    float p0, float pf,
    float v0, float vf,
    float a0, float af,
    float* p, float* v, float* a
) {
    // Quintic polynomial coefficients
    float a0_c = p0;
    float a1_c = v0;
    float a2_c = a0 / 2.0f;
    
    float T2 = T * T;
    float T3 = T2 * T;
    float T4 = T3 * T;
    float T5 = T4 * T;
    
    float a3_c = (20.0f * pf - 20.0f * p0 - (8.0f * vf + 12.0f * v0) * T 
                  - (3.0f * a0 - af) * T2) / (2.0f * T3);
    float a4_c = (30.0f * p0 - 30.0f * pf + (14.0f * vf + 16.0f * v0) * T 
                  + (3.0f * a0 - 2.0f * af) * T2) / (2.0f * T4);
    float a5_c = (12.0f * pf - 12.0f * p0 - (6.0f * vf + 6.0f * v0) * T 
                  - (a0 - af) * T2) / (2.0f * T5);
    
    float t2 = t * t;
    float t3 = t2 * t;
    float t4 = t3 * t;
    float t5 = t4 * t;
    
    // Position
    *p = a0_c + a1_c * t + a2_c * t2 + a3_c * t3 + a4_c * t4 + a5_c * t5;
    
    // Velocity
    *v = a1_c + 2.0f * a2_c * t + 3.0f * a3_c * t2 + 4.0f * a4_c * t3 + 5.0f * a5_c * t4;
    
    // Acceleration
    *a = 2.0f * a2_c + 6.0f * a3_c * t + 12.0f * a4_c * t2 + 20.0f * a5_c * t3;
}

int aet_generate_reverse_trajectory(
    const vehicle_state_t* start_state,
    const vehicle_state_t* end_state,
    float duration,
    aet_trajectory_t* trajectory
) {
    if (!trajectory || !start_state || !end_state) {
        return -1;
    }
    
    trajectory->num_points = AET_TRAJECTORY_POINTS;
    trajectory->total_time = duration;
    
    float max_speed = 0.0f;
    float max_decel = 0.0f;
    float total_distance = 0.0f;
    bool feasible = true;
    
    for (int i = 0; i < AET_TRAJECTORY_POINTS; i++) {
        float t = (float)i / (AET_TRAJECTORY_POINTS - 1) * duration;
        
        trajectory_point_t* point = &trajectory->points[i];
        point->time = t;
        
        // Generate position, velocity, acceleration using quintic polynomial
        quintic_polynomial(
            t, duration,
            start_state->x, end_state->x,
            start_state->speed, end_state->speed,
            start_state->acceleration, end_state->acceleration,
            &point->x, &point->speed, &point->acceleration
        );
        
        // Linear interpolation for heading
        point->heading = start_state->heading + 
                        (end_state->heading - start_state->heading) * (t / duration);
        
        // Steering angle (simplified)
        point->steering = 0.0f;
        point->curvature = 0.0f;
        
        // Track max values
        if (fabsf(point->speed) > max_speed) {
            max_speed = fabsf(point->speed);
        }
        if (point->acceleration < max_decel) {
            max_decel = point->acceleration;
        }
        
        // Calculate distance
        if (i > 0) {
            float dx = point->x - trajectory->points[i-1].x;
            float dy = point->y - trajectory->points[i-1].y;
            total_distance += sqrtf(dx*dx + dy*dy);
        }
    }
    
    trajectory->max_speed = max_speed;
    trajectory->max_deceleration = fabsf(max_decel);
    trajectory->total_distance = total_distance;
    trajectory->feasible = feasible;
    
    return 0;
}

// ==================== Feasibility Check ====================

bool aet_check_trajectory_feasibility(
    const aet_trajectory_t* trajectory,
    const vehicle_state_t* vehicle,
    const sensor_data_t* sensors
) {
    if (!trajectory || !vehicle || !sensors) {
        return false;
    }
    
    // Check max speed
    if (trajectory->max_speed > 5.0f) {  // 18 km/h max reverse speed
        printf("[AET] Trajectory infeasible: max speed too high\n");
        return false;
    }
    
    // Check max deceleration
    if (trajectory->max_deceleration > 8.0f) {  // 0.8g
        printf("[AET] Trajectory infeasible: deceleration too high\n");
        return false;
    }
    
    // Check rear clearance
    if (trajectory->total_distance > sensors->rear_clearance - 1.0f) {
        printf("[AET] Trajectory infeasible: insufficient rear clearance\n");
        return false;
    }
    
    return true;
}

// ==================== Main Control Cycle ====================

int aet_run_control_cycle(
    const vehicle_state_t* vehicle_state,
    const sensor_data_t* sensor_data,
    aet_decision_t* decision,
    aet_trajectory_t* trajectory
) {
    if (!g_initialized || !vehicle_state || !sensor_data || !decision) {
        return -1;
    }
    
    // Step 1: Evaluate decision
    *decision = evaluate_decision(vehicle_state, sensor_data);
    
    // Step 2: If AET triggered, generate trajectory
    if (*decision == AET_DECISION_AET_REVERSE) {
        printf("[AET] AET TRIGGERED! Generating reverse trajectory...\n");
        
        // Define end state (5m behind, stopped)
        vehicle_state_t end_state = {
            .x = vehicle_state->x - 5.0f,
            .y = vehicle_state->y,
            .heading = vehicle_state->heading,
            .speed = 0.0f,
            .acceleration = 0.0f,
            .steering_angle = 0.0f,
            .gear = 1,  // R gear
            .timestamp_us = hal_get_timestamp_us()
        };
        
        // Generate trajectory (3 seconds)
        int ret = aet_generate_reverse_trajectory(
            vehicle_state, &end_state, 3.0f, trajectory
        );
        
        if (ret != 0) {
            printf("[AET] ERROR: Trajectory generation failed\n");
            *decision = AET_DECISION_EMERGENCY_STOP;
            return -1;
        }
        
        // Check feasibility
        if (!aet_check_trajectory_feasibility(trajectory, vehicle_state, sensor_data)) {
            printf("[AET] ERROR: Trajectory not feasible\n");
            *decision = AET_DECISION_EMERGENCY_STOP;
            return -1;
        }
        
        printf("[AET] Trajectory generated: distance=%.2fm, time=%.2fs\n",
               trajectory->total_distance, trajectory->total_time);
    }
    
    return 0;
}

// ==================== Trajectory Execution ====================

int aet_execute_trajectory(const aet_trajectory_t* trajectory)
{
    if (!trajectory || !trajectory->feasible) {
        return -1;
    }
    
    printf("[AET] Executing trajectory...\n");
    
    // Shift to reverse gear
    hal_shift_gear(1);  // R gear
    
    // Execute trajectory points
    for (uint32_t i = 0; i < trajectory->num_points; i++) {
        const trajectory_point_t* point = &trajectory->points[i];
        
        // Set brake pressure based on acceleration
        float brake_pressure = -point->acceleration * 2000.0f;  // Simplified mapping
        hal_set_brake_pressure((uint16_t)brake_pressure);
        
        // Set steering angle
        hal_set_steering_angle(point->steering * 57.3f, 90.0f);  // rad to deg
        
        // Sleep for control cycle
        // In real system, this would be synchronized with control clock
    }
    
    printf("[AET] Trajectory execution completed\n");
    return 0;
}

// ==================== Emergency Functions ====================

void aet_emergency_stop(void)
{
    printf("[AET] EMERGENCY STOP ACTIVATED!\n");
    
    // Maximum braking
    hal_set_brake_pressure(20000);  // Max brake pressure
    
    // Center steering
    hal_set_steering_angle(0.0f, 180.0f);
    
    // Report error
    hal_report_error(0xFFFF, "Emergency stop triggered");
}

// ==================== Status ====================

void aet_get_status(aet_status_t* status)
{
    if (!status) return;
    
    status->initialized = g_initialized;
    status->is_active = false;
    status->fault_codes = 0;
    status->cpu_usage = 0.0f;
    status->memory_usage = 0.0f;
    status->last_update_us = hal_get_timestamp_us();
}

void aet_shutdown(void)
{
    printf("[AET] Shutting down AET system...\n");
    g_initialized = false;
}
