/**
 * AET Emergency Reverse System - Core Header
 * 
 * Platform-independent core algorithms for automatic emergency reverse
 * 
 * @file aet_core.h
 * @version 1.0.0
 * @date 2026-05-12
 */

#ifndef AET_CORE_H
#define AET_CORE_H

#include <stdint.h>
#include <stdbool.h>
#include "hal/hal_interface.h"

#ifdef __cplusplus
extern "C" {
#endif

// ==================== Constants ====================

#define AET_MAX_SENSORS 26          // 8 cameras + 1 LiDAR + 5 radar + 12 ultrasonic
#define AET_MAX_TARGETS 128         // Maximum tracked objects
#define AET_TRAJECTORY_POINTS 100   // Trajectory resolution
#define AET_CONTROL_HZ 20           // Control frequency (50ms cycle)

// ==================== Data Structures ====================

/**
 * Vehicle state
 */
typedef struct {
    float x;                // Position X (m)
    float y;                // Position Y (m)
    float heading;          // Heading angle (rad)
    float speed;            // Speed (m/s)
    float acceleration;     // Acceleration (m/s²)
    float steering_angle;   // Steering angle (rad)
    uint8_t gear;           // Current gear (0=P, 1=R, 2=N, 3=D)
    uint64_t timestamp_us;  // Timestamp
} vehicle_state_t;

/**
 * Detected object
 */
typedef struct {
    uint32_t id;            // Object ID
    float x;                // Position X (m)
    float y;                // Position Y (m)
    float z;                // Position Z (m)
    float vx;               // Velocity X (m/s)
    float vy;               // Velocity Y (m/s)
    float length;           // Object length (m)
    float width;            // Object width (m)
    float height;           // Object height (m)
    float confidence;       // Detection confidence [0, 1]
    uint8_t object_type;    // 0=vehicle, 1=pedestrian, 2=bicycle, 3=obstacle
    uint64_t timestamp_us;  // Timestamp
} detected_object_t;

/**
 * Sensor data
 */
typedef struct {
    detected_object_t objects[AET_MAX_TARGETS];
    uint32_t object_count;
    
    // Environment
    float road_curvature;   // Road curvature
    float road_slope;       // Road slope (degrees)
    float friction_coeff;   // Road friction coefficient (0.3-1.0)
    
    // Clearance measurements
    float front_clearance;  // Front clearance (m)
    float rear_clearance;   // Rear clearance (m)
    float left_clearance;   // Left clearance (m)
    float right_clearance;  // Right clearance (m)
    
    uint64_t timestamp_us;  // Timestamp
} sensor_data_t;

/**
 * AET decision
 */
typedef enum {
    AET_DECISION_NONE = 0,          // No action
    AET_DECISION_AEB_ONLY = 1,      // AEB only
    AET_DECISION_AET_REVERSE = 2,   // AET reverse
    AET_DECISION_AES_LATERAL = 3,   // AES lateral escape
    AET_DECISION_EMERGENCY_STOP = 4 // Emergency stop
} aet_decision_t;

/**
 * AET trajectory point
 */
typedef struct {
    float x;            // Position X (m)
    float y;            // Position Y (m)
    float heading;      // Heading (rad)
    float speed;        // Speed (m/s)
    float acceleration; // Acceleration (m/s²)
    float steering;     // Steering angle (rad)
    float curvature;    // Path curvature (1/m)
    float time;         // Time from start (s)
} trajectory_point_t;

/**
 * AET trajectory
 */
typedef struct {
    trajectory_point_t points[AET_TRAJECTORY_POINTS];
    uint32_t num_points;
    float total_time;           // Total trajectory time (s)
    float total_distance;       // Total distance (m)
    float max_speed;            // Max speed (m/s)
    float max_deceleration;     // Max deceleration (m/s²)
    bool feasible;              // Is trajectory feasible
} aet_trajectory_t;

// ==================== Core API ====================

/**
 * Initialize AET system
 * 
 * @param platform Target platform
 * @return 0 on success
 */
int aet_init(aet_platform_t platform);

/**
 * Run AET control cycle (called at 20Hz)
 * 
 * @param vehicle_state Current vehicle state
 * @param sensor_data Sensor perception data
 * @param decision Output decision
 * @param trajectory Output trajectory (if AET triggered)
 * @return 0 on success
 */
int aet_run_control_cycle(
    const vehicle_state_t* vehicle_state,
    const sensor_data_t* sensor_data,
    aet_decision_t* decision,
    aet_trajectory_t* trajectory
);

/**
 * Calculate Time To Collision (TTC)
 * 
 * @param distance Distance to obstacle (m)
 * @param relative_speed Relative speed (m/s)
 * @return TTC in seconds
 */
float aet_calc_ttc(float distance, float relative_speed);

/**
 * Calculate safe stopping distance
 * 
 * @param speed Current speed (m/s)
 * @param deceleration Max deceleration (m/s²)
 * @param reaction_time Driver reaction time (s)
 * @return Safe stopping distance (m)
 */
float aet_calc_stopping_distance(
    float speed,
    float deceleration,
    float reaction_time
);

/**
 * Generate reverse trajectory using quintic polynomial
 * 
 * @param start_state Start vehicle state
 * @param end_state End vehicle state
 * @param duration Trajectory duration (s)
 * @param trajectory Output trajectory
 * @return 0 on success
 */
int aet_generate_reverse_trajectory(
    const vehicle_state_t* start_state,
    const vehicle_state_t* end_state,
    float duration,
    aet_trajectory_t* trajectory
);

/**
 * Check trajectory feasibility
 * 
 * @param trajectory Input trajectory
 * @param vehicle_state Current vehicle state
 * @param sensor_data Environment data
 * @return true if feasible
 */
bool aet_check_trajectory_feasibility(
    const aet_trajectory_t* trajectory,
    const vehicle_state_t* vehicle_state,
    const sensor_data_t* sensor_data
);

/**
 * Execute trajectory (send commands to vehicle)
 * 
 * @param trajectory Trajectory to execute
 * @return 0 on success
 */
int aet_execute_trajectory(const aet_trajectory_t* trajectory);

/**
 * Emergency stop
 */
void aet_emergency_stop(void);

/**
 * Get AET system status
 */
typedef struct {
    bool initialized;
    bool is_active;
    uint32_t fault_codes;
    float cpu_usage;
    float memory_usage;
    uint64_t last_update_us;
} aet_status_t;

void aet_get_status(aet_status_t* status);

/**
 * Shutdown AET system
 */
void aet_shutdown(void);

#ifdef __cplusplus
}
#endif

#endif // AET_CORE_H
