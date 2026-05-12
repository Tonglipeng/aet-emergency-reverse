/**
 * AET Emergency Reverse System - Platform Abstraction Layer
 * 
 * This header defines the hardware abstraction interface that allows
 * AET core algorithms to run on multiple automotive platforms:
 * - NVIDIA Orin-X (DRIVE OS + CUDA + TensorRT)
 * - Horizon Journey 5 (Together OS + BPU + AIDI)
 * - Qualcomm SA8775P (Snapdragon Ride + SNPE + Hexagon DSP)
 * 
 * @file hal_interface.h
 * @version 1.0.0
 * @date 2026-05-12
 */

#ifndef HAL_INTERFACE_H
#define HAL_INTERFACE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// ==================== Platform Detection ====================

typedef enum {
    PLATFORM_NVIDIA_ORIN = 0,
    PLATFORM_HORIZON_J5 = 1,
    PLATFORM_QUALCOMM_SA8775P = 2
} aet_platform_t;

/**
 * Get current platform
 */
aet_platform_t hal_get_platform(void);

// ==================== AI Accelerator Interface ====================

/**
 * Initialize AI accelerator (GPU/BPU/NPU/DSP)
 */
int hal_ai_accelerator_init(void);

/**
 * Run inference on AI accelerator
 * 
 * @param model_handle Model identifier
 * @param input_data Input tensor data
 * @param input_size Input tensor size
 * @param output_data Output tensor data
 * @param output_size Output tensor size
 * @return 0 on success, negative on error
 */
int hal_ai_inference(
    void* model_handle,
    const float* input_data,
    size_t input_size,
    float* output_data,
    size_t output_size
);

/**
 * Load AI model from file
 * 
 * NVIDIA: TensorRT engine file
 * Horizon: BPU binary file
 * Qualcomm: SNPE DLC file
 */
void* hal_load_model(const char* model_path);

/**
 * Unload AI model
 */
void hal_unload_model(void* model_handle);

// ==================== Sensor Interface ====================

/**
 * Initialize camera sensor
 * 
 * @param camera_id Camera index (0-7)
 * @param width Image width
 * @param height Image height
 * @param fps Frame rate
 * @return 0 on success
 */
int hal_camera_init(uint8_t camera_id, uint32_t width, uint32_t height, uint32_t fps);

/**
 * Capture frame from camera
 * 
 * @param camera_id Camera index
 * @param frame_buffer Output buffer
 * @param buffer_size Buffer size
 * @param timestamp Frame timestamp (microseconds)
 * @return 0 on success
 */
int hal_camera_capture(
    uint8_t camera_id,
    void* frame_buffer,
    size_t buffer_size,
    uint64_t* timestamp
);

/**
 * Initialize radar sensor
 */
int hal_radar_init(uint8_t radar_id);

/**
 * Get radar targets
 */
int hal_radar_get_targets(
    uint8_t radar_id,
    void* target_buffer,
    size_t buffer_size,
    uint32_t* target_count
);

// ==================== CAN-FD Communication ====================

/**
 * Initialize CAN-FD interface
 */
int hal_can_init(uint8_t can_channel, uint32_t bitrate);

/**
 * Send CAN-FD message
 * 
 * @param can_channel CAN channel (0-5)
 * @param msg_id Message ID
 * @param data Message data
 * @param data_len Data length (0-64 bytes for CAN-FD)
 * @return 0 on success
 */
int hal_can_send(
    uint8_t can_channel,
    uint32_t msg_id,
    const uint8_t* data,
    size_t data_len
);

/**
 * Receive CAN-FD message
 */
int hal_can_receive(
    uint8_t can_channel,
    uint32_t* msg_id,
    uint8_t* data,
    size_t* data_len,
    uint32_t timeout_ms
);

// ==================== Vehicle Control Interface ====================

/**
 * Set brake pressure
 * 
 * @param pressure_kPa Brake pressure in kPa (0-20000)
 * @return 0 on success
 */
int hal_set_brake_pressure(uint16_t pressure_kPa);

/**
 * Set steering angle
 * 
 * @param angle_deg Steering angle in degrees (-35 to +35)
 * @param rate_deg_s Steering rate in degrees/second
 * @return 0 on success
 */
int hal_set_steering_angle(float angle_deg, float rate_deg_s);

/**
 * Shift gear
 * 
 * @param gear 0=P, 1=R, 2=N, 3=D
 * @return 0 on success
 */
int hal_shift_gear(uint8_t gear);

/**
 * Get vehicle speed
 * 
 * @return Speed in km/h
 */
float hal_get_vehicle_speed(void);

// ==================== Time Synchronization ====================

/**
 * Get high-precision timestamp
 * 
 * @return Timestamp in microseconds
 */
uint64_t hal_get_timestamp_us(void);

/**
 * Synchronize with PTP (Precision Time Protocol)
 */
int hal_ptp_sync(void);

// ==================== Memory Management ====================

/**
 * Allocate DMA-capable memory
 */
void* hal_malloc_dma(size_t size);

/**
 * Free DMA memory
 */
void hal_free_dma(void* ptr);

// ==================== Error Handling ====================

/**
 * Report error to safety monitor
 */
void hal_report_error(uint32_t error_code, const char* message);

/**
 * Trigger safety降级 (degradation)
 */
void hal_trigger_safety_degradation(uint8_t level);

#ifdef __cplusplus
}
#endif

#endif // HAL_INTERFACE_H
