/*
 * File:          progress2.c
 * Date:
 * Description:
 * Author:
 * Modifications:
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/camera.h>

#define MAX_SPEED 5.24

int main() {
  wb_robot_init();
  int time_step = wb_robot_get_basic_time_step();
  
  // Initialize wheel motors
  WbDeviceTag left_wheel = wb_robot_get_device("left wheel");
  WbDeviceTag right_wheel = wb_robot_get_device("right wheel");
  
  // Configure wheels for velocity control
  wb_motor_set_position(left_wheel, INFINITY);
  wb_motor_set_position(right_wheel, INFINITY);
  wb_motor_set_velocity(left_wheel, 0.0);
  wb_motor_set_velocity(right_wheel, 0.0);
  
  // Initialize camera sensor
  WbDeviceTag camera = wb_robot_get_device("CAM");
  wb_camera_enable(camera, time_step);
  
  // Allow camera to initialize
  for (int step = 0; step < 10; step++)
    wb_robot_step(time_step);
  
  int img_width = wb_camera_get_width(camera);
  int img_height = wb_camera_get_height(camera);
  
  int is_green_detected = 0;
  int is_blue_detected = 0;
  
  // Main control loop
  while (wb_robot_step(time_step) != -1) {
    const unsigned char *cam_image = wb_camera_get_image(camera);
    
    int green_count = 0;
    int blue_count = 0;
    
    // Analyze center portion of image
    for (int row = img_height / 3; row < 2 * img_height / 3; row++) {
      for (int col = img_width / 3; col < 2 * img_width / 3; col++) {
        int red_val = wb_camera_image_get_red(cam_image, img_width, col, row);
        int green_val = wb_camera_image_get_green(cam_image, img_width, col, row);
        int blue_val = wb_camera_image_get_blue(cam_image, img_width, col, row);
        
        if (green_val > 150 && red_val < 120 && blue_val < 120)
          green_count++;
        else if (blue_val > 180 && red_val < 100 && green_val < 150)
          blue_count++;
      }
    }
    
    // Process color detection
    if (green_count > 200 && !is_green_detected) {
      printf("GREEN color identified!\n");
      is_green_detected = 1;
      is_blue_detected = 0;
    }
    else if (blue_count > 200 && !is_blue_detected) {
      printf("BLUE color identified!\n");
      is_blue_detected = 1;
      is_green_detected = 0;
    }
    
    // Drive forward continuously
    wb_motor_set_velocity(left_wheel, MAX_SPEED);
    wb_motor_set_velocity(right_wheel, MAX_SPEED);
  }
  
  wb_robot_cleanup();
  return 0;
}