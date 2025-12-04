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

  // Get wheel devices
  WbDeviceTag left_wheel = wb_robot_get_device("left wheel");
  WbDeviceTag right_wheel = wb_robot_get_device("right wheel");

  // Set wheels for velocity control
  wb_motor_set_position(left_wheel, INFINITY);
  wb_motor_set_position(right_wheel, INFINITY);
  wb_motor_set_velocity(left_wheel, 0.0);
  wb_motor_set_velocity(right_wheel, 0.0);

  // Enable camera
  WbDeviceTag camera = wb_robot_get_device("CAM");
  wb_camera_enable(camera, time_step);

  // Wait a few steps for the camera to start
  for (int i = 0; i < 10; i++)
    wb_robot_step(time_step);

  int width = wb_camera_get_width(camera);
  int height = wb_camera_get_height(camera);

  int detected_blue = 0;
  int detected_green = 0;

  // Move and scan continuously
  while (wb_robot_step(time_step) != -1) {

    const unsigned char *image = wb_camera_get_image(camera);

    int green_pixels = 0;
    int blue_pixels = 0;

    // Scan central region of the camera image
    for (int y = height / 3; y < 2 * height / 3; y++) {
      for (int x = width / 3; x < 2 * width / 3; x++) {

        int r = wb_camera_image_get_red(image, width, x, y);
        int g = wb_camera_image_get_green(image, width, x, y);
        int b = wb_camera_image_get_blue(image, width, x, y);

        if (g > 150 && r < 120 && b < 120)
          green_pixels++;
        else if (b > 180 && r < 100 && g < 150)
          blue_pixels++;
      }
    }

    // Check which color dominates
    if (green_pixels > 200 && !detected_green) {
      printf("Detected GREEN color!\n");
      detected_green = 1;
      detected_blue = 0;  // reset other
    }
    else if (blue_pixels > 200 && !detected_blue) {
      printf("Detected BLUE color!\n");
      detected_blue = 1;
      detected_green = 0;  // reset other
    }

    // Keep moving forward
    wb_motor_set_velocity(left_wheel, MAX_SPEED);
    wb_motor_set_velocity(right_wheel, MAX_SPEED);
  }

  wb_robot_cleanup();
  return 0;
}