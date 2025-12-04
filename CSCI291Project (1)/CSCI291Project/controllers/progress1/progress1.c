/* Include necessary Webots libraries for robot control and motors */
#include <webots/robot.h>
#include <webots/motor.h>
#include <stdio.h>
/* Define simulation timestep and maximum wheel speed */
#define TIME_STEP 64
#define MAX_SPEED 6.28  /* maximum velocity for Pioneer-3dx wheels in rad/s */
/* Main program - controls robot movement through timed states */
int main(int argc, char **argv) {
  wb_robot_init();  /* initialize the Webots robot API */
  
  /* get device handles for left and right wheel motors */
  WbDeviceTag left_motor = wb_robot_get_device("left wheel");
  WbDeviceTag right_motor = wb_robot_get_device("right wheel");
  
  /* configure motors for velocity control mode instead of position control */
  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);
  
  /* ensure robot starts from a stopped state */
  wb_motor_set_velocity(left_motor, 0.0);
  wb_motor_set_velocity(right_motor, 0.0);
  
  /* main control loop - runs until simulation ends */
  while (wb_robot_step(TIME_STEP) != -1) {
    /* get current simulation time for state transitions */
    double time = wb_robot_get_time();
    double left_speed = 0;
    double right_speed = 0;
    
    /* state 1: move forward at half speed for first 2.0 seconds */
    if (time < 2.0) {
      printf("Time: %.2f - Moving forward\n", time);
      left_speed = MAX_SPEED*0.5;
      right_speed = MAX_SPEED*0.5;
    }
    /* state 2: stop and pause for 0.5 seconds */
    else if (time < 2.5){
      printf("Time: %.2f - Pausing\n", time);
      left_speed = 0.0;
      right_speed = 0.0;
    }
    /* state 3: turn left by reversing left wheel for 1.0 seconds */
    else if (time < 3.5) {
      printf("Time: %.2f - Turning left\n", time);
      left_speed = -MAX_SPEED * 0.5;
      right_speed = MAX_SPEED * 0.0;
    }
    /* state 4: stop and pause for 0.5 seconds */
    else if (time < 4.0){
      printf("Time: %.2f - Pausing\n", time);
      left_speed = 0.0;
      right_speed = 0.0;
    }
    /* state 5: turn right by reversing right wheel for 1.0 seconds */
    else if (time < 5.0) {
      printf("Time: %.2f - Turning right\n", time);
      left_speed = MAX_SPEED * 0.0;
      right_speed = -MAX_SPEED * 0.5;
    }
    /* state 6: stop and pause for 0.5 seconds */
    else if (time < 5.5){
      printf("Time: %.2f - Pausing\n", time);
      left_speed = 0.0;
      right_speed = 0.0;
    }
    /* state 7: move backward at half speed for 1.0 seconds */
    else if (time < 6.5) {
      printf("Time: %.2f - Moving backward\n", time);
      left_speed = -MAX_SPEED*0.5;
      right_speed = -MAX_SPEED*0.5;
    }
    /* state 8: final stop - robot remains stationary */
    else {
      printf("Time: %.2f - Final Stop\n", time);
      left_speed = 0.0;
      right_speed = 0.0;
    }
    
    /* apply calculated speeds to both motors */
    wb_motor_set_velocity(left_motor, left_speed);
    wb_motor_set_velocity(right_motor, right_speed);
  };
  
  /* clean up Webots resources before program termination */
  wb_robot_cleanup();
  return 0;
}