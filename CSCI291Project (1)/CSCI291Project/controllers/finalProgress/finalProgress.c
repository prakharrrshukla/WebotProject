/*
 * File:   finalProgress.c
 * Authors: Prakhar_Sameer
 */

#include <stdio.h>
#include <stdlib.h> 
#include <stdbool.h>
#include <math.h>
#include <time.h>   
#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/camera.h>
#include <webots/distance_sensor.h>

//  Simulation Settings 
#define STEP_DURATION 64
#define MOTOR_MAX 6.28

//  Logic Tuning 
#define BLOB_CLOSE_LIMIT 60 

//  Vision Thresholds 
#define FLOOR_HIT_MIN 400 
#define WRONG_WAY_MAX 200 

// Safety 
#define WALL_SAFETY_LIMIT 950.0 
#define OBSTACLE_DIST 300.0 
#define MAX_CHARGE_CYCLES 180 

// Mission 
#define MAX_SCORE 3 
#define FIND_BLUE 0
#define FIND_GREEN 1

int main(int argc, char **argv) {
  wb_robot_init();
  srand(time(NULL)); 

  printf(" CONTROLLER STARTED \n");

  // 1. Device Setup
  WbDeviceTag motor_L = wb_robot_get_device("left wheel");
  WbDeviceTag motor_R = wb_robot_get_device("right wheel");
  wb_motor_set_position(motor_L, INFINITY);
  wb_motor_set_position(motor_R, INFINITY);
  wb_motor_set_velocity(motor_L, 0.0);
  wb_motor_set_velocity(motor_R, 0.0);

  WbDeviceTag cam = wb_robot_get_device("CAM");
  wb_camera_enable(cam, STEP_DURATION);
  int cam_w = wb_camera_get_width(cam);
  int cam_h = wb_camera_get_height(cam);

  WbDeviceTag dist_sens[8];
  char buf[10];
  for (int k = 0; k < 8; k++) {
    sprintf(buf, "so%d", k); 
    dist_sens[k] = wb_robot_get_device(buf);
    if (dist_sens[k]) wb_distance_sensor_enable(dist_sens[k], STEP_DURATION);
  }

  // LOGIC VARIABLES 
  bool status_backup = false;
  bool status_rotate = false; 
  bool status_charge = false; 
  bool status_adjust = false; 
  bool status_dance = false;
  bool task_finished = false; 
   
  int main_clock = 0;
  int charge_clock = 0;
  int wander_clock = 0; 
   
  // Start looking for GREEN (to Black floor)
  int active_mode = FIND_GREEN; 
  int collected_count = 0;

  while (wb_robot_step(STEP_DURATION) != -1) {
     
     // MISSION CHECK
     if (collected_count >= MAX_SCORE) {
         if (!task_finished) {
             printf("\n>>> MISSION COMPLETE: %d items sorted. <<<\n\n", collected_count);
             task_finished = true;
         }
         wb_motor_set_velocity(motor_L, 0.0);
         wb_motor_set_velocity(motor_R, 0.0);
         continue; 
     }

     // 1. SENSOR READINGS
     const unsigned char *frame = wb_camera_get_image(cam);
     
     double d_front = (wb_distance_sensor_get_value(dist_sens[3]) + wb_distance_sensor_get_value(dist_sens[4])) / 2.0;
     double d_left = wb_distance_sensor_get_value(dist_sens[0]);
     double d_right = wb_distance_sensor_get_value(dist_sens[7]);

     int target_pixels = 0;
     int x_total = 0;
     
     int floor_red_px = 0;   
     int floor_dark_px = 0; 

     // 2. VISION PROCESSING
     if (frame) {
         for (int x = 0; x < cam_w; x += 4) { 
           for (int y = 0; y < cam_h; y += 4) {
             int r = wb_camera_image_get_red(frame, cam_w, x, y);
             int g = wb_camera_image_get_green(frame, cam_w, x, y);
             int b = wb_camera_image_get_blue(frame, cam_w, x, y);

             // Ball Detection
             bool blue_obj = (b > 100 && b > g * 1.5 && b > r * 1.5);
             bool green_obj = (g > 80 && g > r * 1.2 && g > b * 1.2); 

             if (active_mode == FIND_BLUE && blue_obj) {
                 target_pixels++;
                 x_total += x;
             } 
             else if (active_mode == FIND_GREEN && green_obj) {
                 target_pixels++;
                 x_total += x;
             }

             // FLOOR DETECTION 
             if (y > cam_h * 0.5) {
                 // Red Floor Logic 
                 if (r > 160 && g < 100 && b < 100) floor_red_px++;
                 
                 // Black Floor Logic 
                 if (r < 50 && g < 50 && b < 50) floor_dark_px++;
             }
           }
         }
     }

     int obj_center = -1;
     if (target_pixels > 0) {
       obj_center = x_total / target_pixels;
     }

     double v_left = 0.0;
     double v_right = 0.0;

     // 3. LOGIC FLOW 

     // A. DANCE (Celebration)
     if (status_dance) {
         if ((main_clock / 4) % 2 == 0) { v_left = MOTOR_MAX * 0.5; v_right = -MOTOR_MAX * 0.5; }
         else { v_left = -MOTOR_MAX * 0.5; v_right = MOTOR_MAX * 0.5; }
         main_clock--;
         if (main_clock <= 0) {
             status_dance = false;
             status_backup = true;
             main_clock = 20; 
             printf("Dance done. Backing up.\n");
         }
     }

     // B. BACKUP
     else if (status_backup) {
        v_left = -MOTOR_MAX * 0.8;
        v_right = -MOTOR_MAX * 0.8;
        main_clock--;
        if (main_clock <= 0) {
          status_backup = false;
          status_rotate = true; 
          main_clock = 25; 
          printf("Backup done. Rotating.\n");
        }
     }
     
     // C. ROTATE (Turn Around)
     else if (status_rotate) {
        v_left = MOTOR_MAX * 0.6;
        v_right = -MOTOR_MAX * 0.6;
        main_clock--;
        if (main_clock <= 0) {
          status_rotate = false;
          status_charge = false; 
          wander_clock = 0; 
          printf("Resuming search.\n");
        }
     }
     
     // D. ADJUST (Repositioning)
     else if (status_adjust) {
         v_left = MOTOR_MAX * 0.8;
         v_right = -MOTOR_MAX * 0.8; 
         main_clock--;
         if (main_clock <= 0) {
             status_adjust = false;
             printf("Adjustment done.\n");
         }
     }

     // E. CHARGE (Blind Push)
     else if (status_charge) {
         v_left = MOTOR_MAX;
         v_right = MOTOR_MAX;
         charge_clock++; 

         bool success = false;
         bool abort = false;

         // SUCCESS CHECK: FLOOR COLOR
         // Blue -> Red Floor 
         if (active_mode == FIND_BLUE && floor_red_px > FLOOR_HIT_MIN) {
             printf(">> BLUE SCORED (Red Floor)! Next: GREEN. <<\n");
             success = true;
             active_mode = FIND_GREEN; 
         } 
         // Green -> Black Floor
         else if (active_mode == FIND_GREEN && floor_dark_px > FLOOR_HIT_MIN) {
             printf(">> GREEN SCORED (Black Floor)! Next: BLUE. <<\n");
             success = true;
             active_mode = FIND_BLUE; 
         }
         
         // SAFETY CHECK: WALL 
         if (d_front > WALL_SAFETY_LIMIT) {
              printf(">> WALL SAFETY STOP (%.2f). Counting Score.\n", d_front);
              success = true;
              
              if (active_mode == FIND_BLUE) active_mode = FIND_GREEN;
              else active_mode = FIND_BLUE;
         }
         
         // FAILSAFES
         if (charge_clock > MAX_CHARGE_CYCLES) abort = true;
         // Wrong Floor Checks
         if (active_mode == FIND_GREEN && floor_red_px > WRONG_WAY_MAX) abort = true;
         if (active_mode == FIND_BLUE && floor_dark_px > WRONG_WAY_MAX) abort = true;

         if (success) {
             collected_count++;
             status_charge = false;
             status_dance = true; 
             main_clock = 15; 
         }
         else if (abort) {
             status_charge = false;
             status_adjust = true; 
             main_clock = 20; 
         }
     }

     // F. CHASE (Visual)
     else if (obj_center != -1) {
        wander_clock = 0; 
        
        // Wrong Way Check
        bool wrong_path = false;
        if (active_mode == FIND_GREEN && floor_red_px > WRONG_WAY_MAX) wrong_path = true;
        if (active_mode == FIND_BLUE && floor_dark_px > WRONG_WAY_MAX) wrong_path = true;

        if (wrong_path) {
            status_adjust = true;
            main_clock = 15; 
        } 
        else {
            // Speed Control
            double base_spd = MOTOR_MAX * 0.8;
            if (target_pixels > 20) base_spd = MOTOR_MAX * 0.5; 
            
            int err = (cam_w / 2) - obj_center;
            double steer = err * 0.005; 
            
            v_left = base_spd - steer;
            v_right = base_spd + steer;

            if (target_pixels > BLOB_CLOSE_LIMIT) {
                if(active_mode == FIND_GREEN) printf("Locking on GREEN...\n");
                else printf("Locking on BLUE...\n");
                
                status_charge = true; 
                charge_clock = 0; 
            }
        }
     }
     
     // G. WANDER (Search)
     else {
        wander_clock++;
        if (wander_clock < 50) { 
           // Spin
           v_left = -MOTOR_MAX * 0.4;
           v_right = MOTOR_MAX * 0.4;
        } 
        else {
           // Drive
           if (d_front > OBSTACLE_DIST || d_left > OBSTACLE_DIST || d_right > OBSTACLE_DIST) {
               v_left = -MOTOR_MAX * 0.3;
               v_right = -MOTOR_MAX * 0.5; 
               wander_clock = 0; 
           } else {
               v_left = MOTOR_MAX * 0.6;
               v_right = MOTOR_MAX * 0.6;
           }
           if (wander_clock > 200) wander_clock = 0;
        }
     }

     // Actuate
     if (v_left > MOTOR_MAX) v_left = MOTOR_MAX;
     if (v_left < -MOTOR_MAX) v_left = -MOTOR_MAX;
     if (v_right > MOTOR_MAX) v_right = MOTOR_MAX;
     if (v_right < -MOTOR_MAX) v_right = -MOTOR_MAX;

     wb_motor_set_velocity(motor_L, v_left);
     wb_motor_set_velocity(motor_R, v_right);
  }

  wb_robot_cleanup();
  return 0;
}