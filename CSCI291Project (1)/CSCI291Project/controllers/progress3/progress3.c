/*
 * File:          progress3.c
 * Description:   Randomly pick BLUE or GREEN ball and move toward that ball
 */

#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <stdbool.h>
#include <math.h>

#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/camera.h>

#define MAX_SPEED 5.0
#define CAM_STEP 2              // Skip some pixels for speed
#define MIN_TARGET_PIXELS 8     // Minimum pixels to "see" the ball
#define STEER_K 0.02

#define COLOR_GREEN 0
#define COLOR_BLUE  1

int main(int argc, char **argv) {
  wb_robot_init();

  int time_step = wb_robot_get_basic_time_step();

  // Motors
  WbDeviceTag leftWheel  = wb_robot_get_device("left wheel");
  WbDeviceTag rightWheel = wb_robot_get_device("right wheel");

  wb_motor_set_position(leftWheel, INFINITY);
  wb_motor_set_position(rightWheel, INFINITY);
  wb_motor_set_velocity(leftWheel, 0.0);
  wb_motor_set_velocity(rightWheel, 0.0);

  // Camera
  WbDeviceTag cam = wb_robot_get_device("CAM");
  wb_camera_enable(cam, time_step);

  int width  = wb_camera_get_width(cam);
  int height = wb_camera_get_height(cam);

  // Randomly select target color once
  srand((unsigned)time(NULL));
  int targetColor = rand() % 2;  // 0 = green, 1 = blue

  if (targetColor == COLOR_GREEN)
    printf("Target selected: GREEN ball\n");
  else
    printf("Target selected: BLUE ball\n");

  // Camera warm up
  for (int i = 0; i < 10; i++)
    wb_robot_step(time_step);

  int detectionAnnounced = 0;

  while (wb_robot_step(time_step) != -1) {
    const unsigned char *image = wb_camera_get_image(cam);

    int sumX = 0;
    int count = 0;

    // Scan image for ONLY the selected color
    for (int y = 0; y < height; y += CAM_STEP) {
      for (int x = 0; x < width; x += CAM_STEP) {
        int r = wb_camera_image_get_red(image, width, x, y);
        int g = wb_camera_image_get_green(image, width, x, y);
        int b = wb_camera_image_get_blue(image, width, x, y);

        bool match = false;

        if (targetColor == COLOR_GREEN) {
          // relaxed green detection
          if (g > 80 && g > r + 15 && g > b + 15)
            match = true;
        } else { // COLOR_BLUE
          // relaxed blue detection
          if (b > 80 && b > g + 10 && b > r + 10)
            match = true;
        }

        if (match) {
          sumX += x;
          count++;
        }
      }
    }

    double leftSpeed = 0.0;
    double rightSpeed = 0.0;

    if (count >= MIN_TARGET_PIXELS) {
      // Ball detected, move toward it
      int avgX = sumX / count;
      int center = width / 2;
      int error = center - avgX; // positive if ball is left of center

      double base = MAX_SPEED * 0.8;
      double steer = STEER_K * error;

      leftSpeed  = base - steer;
      rightSpeed = base + steer;

      // If ball is very big in image, slow down
      if (count > MIN_TARGET_PIXELS * 10) {
        leftSpeed  *= 0.4;
        rightSpeed *= 0.4;
      }

      if (!detectionAnnounced) {
        if (targetColor == COLOR_GREEN)
          printf("GREEN ball detected, moving towards it\n");
        else
          printf("BLUE ball detected, moving towards it\n");
        detectionAnnounced = 1;
      }

      // Optional debug
      // printf("Detected pixels = %d, error = %d\n", count, error);

    } else {
      // No ball in sight, search pattern: move forward with gentle curve
      detectionAnnounced = 0; // allow message again when detected later

      double t = wb_robot_get_time();
      double wobble = sin(t * 0.8); // between -1 and 1

      double base = MAX_SPEED * 0.4;
      double diff = wobble * MAX_SPEED * 0.2;

      leftSpeed  = base + diff;
      rightSpeed = base - diff;
    }

    // Clamp speeds
    if (leftSpeed > MAX_SPEED) leftSpeed = MAX_SPEED;
    if (leftSpeed < -MAX_SPEED) leftSpeed = -MAX_SPEED;
    if (rightSpeed > MAX_SPEED) rightSpeed = MAX_SPEED;
    if (rightSpeed < -MAX_SPEED) rightSpeed = -MAX_SPEED;

    wb_motor_set_velocity(leftWheel, leftSpeed);
    wb_motor_set_velocity(rightWheel, rightSpeed);
  }

  wb_robot_cleanup();
  return 0;
}
