from math import pi, sin
from time import ticks_us, ticks_diff

S0_IDLE = 0
S1_FOLLOW_START = 1
S2_DEPART = 2
S3_FIND_TARGET = 3
S4_FOLLOW_NEW = 4
S5_FOLLOW_LINE = 5
S6_FOLLOW_LEFT = 6
S7_ENTER_GARAGE = 7
S8_TURN_WEST = 8
S9_MOVE_TO_WALL = 9
S10_TURN_SOUTH = 10
S11_FIND_LINE = 11
S12_FOLLOW_TO_BAR = 12
S13_CENTER_INTERSECTION = 13
S14_TURN_EAST = 14
S15_DRIVE_EAST = 15
S16_REVERSE = 16
S17_TURN_SOUTH = 17
S18_FIND_SOUTH_LINE = 18
S19_FOLLOW_SOUTH = 19
S20_CENTER_INTERSECTION = 20
S21_TURN_WEST = 21
S22_FIND_CIRCLE = 22
S23_CIRCLE_TO_EAST = 23
S24_CIRCLE_TO_WEST = 24
S25_FIND_FINAL_LINE = 25
S26_FOLLOW_SLALOM = 26
S27_HALF_HEART = 27
S28_TURN_SOUTHEAST = 28
S29_REVERSE_NORTHWEST = 29
S30_STOP = 30
S31_FAULT = 31
class TaskLine:

    # Shared: sensor thresholds and robot movement
    wheel_radius_m = 0.035
    line_total_min = 0.50
    white_total_max = 0.38
    wall_speed = 3.25
    heading_cw_sign = 1
    heading_tolerance = 2 * pi / 180
    turn_timeout_us = 8000000

    # S8, S14 and S21: maximum wheel setpoint change per task update
    turn_setpoint_step = 0.3  # rad/s per 30 ms update

    # S1: follow the starting line
    start_distance_m = 0.2
    # S2-S3: leave the original line and find the next line
    departure_left_m = 0.08
    direction = -1
    lane_white_max = 0.30
    find_target_yaw = 0.5
    # S5: follow the new line; S6: follow through the left turn
    normal_follow_distance_m = 0.2
    right_line_setpoint_mm = -11
    # S7-S8: enter the garage and turn west
    garage_distance_m = 0.045
    west_slow_angle = 25 * pi / 180
    # S10: reverse turn south after reaching the wall
    south_slow_reverse = -1  # rad/s
    south_fast_reverse = 3  # rad/s
    # S12-S13: detect the first bar and center the first intersection
    bar_total_min = 7.5
    bar_samples = 2
    intersection_center_m = 0.035
    # S14-S15: turn east and drive east
    east_arc_inner_speed = -2
    east_arc_outer_speed = 2
    east_distance_m = 0.310
    # S16-S19: reverse, turn south, and follow the south line
    reverse_stop_early_m = 0.030
    reverse_speed = 3.0  # rad/s
    south_min_follow_m = 0.07
    # S20: center the second intersection after detecting white
    second_intersection_center_m = 0.015  # 25 mm
    # S17 and S21: in-place turns; S18, S22 and S25: line searches
    turnaround_speed = 2.5
    east_line_search_us = 5000000
    # S23-S24: headings for the two halves of the circle
    circle_heading_tolerance = 15 * pi / 180

    # S26: slalom starting settings
    slalom_distance_m = 1 
    slalom_speed = 2.75  # rad/s
    slalom_kp = 0.25  # (rad/s)/mm
    slalom_correction_fraction = 0.8
    half_heart_speed = 3.75  # rad/s
    heart_kp = 0.15

    # S28-S29: face southeast and reverse northwest
    northwest_angle = 43 * pi / 180  # degrees north of west when reversing
    northwest_distance_m = 0.385
    northwest_reverse_speed = 4.0  # rad/s

    


    def __init__(self, read_values, calibration, positions,
                 left_sp, right_sp, base_speed, line_kp,
                 line_go, l_go, r_go, imu_data, imu_go, 
                 yaw_rate_sp, yaw_kp, wheel_sp_limit, lane_go,
                 lane_done, left_omega_measured, right_omega_measured,
                 sensor_odd, sensor_even, bump):

        self.read_values = read_values
        self.calibration = calibration
        self.positions = positions
        self.weights = [0.0]*len(positions)
        self.state = S0_IDLE

        self.left_sp = left_sp
        self.right_sp = right_sp
        self.base_speed = base_speed
        
        self.line_kp = line_kp

        self.line_go = line_go
        self.l_go = l_go
        self.r_go = r_go

        #imu setup
        self.imu_data = imu_data
        self.imu_go = imu_go
        self.yaw_rate_sp = yaw_rate_sp
        self.yaw_kp = yaw_kp
        self.wheel_sp_limit = wheel_sp_limit    
        self.lane_go = lane_go   
        self.lane_done = lane_done

        self.left_omega_measured = left_omega_measured
        self.right_omega_measured = right_omega_measured

        self.sensor_odd = sensor_odd
        self.sensor_even = sensor_even
        self.bump = bump

        #lane changing variables
        self.follow_start_time = 0
        self.last_update_time = 0
        self.heading_start = 0
        self.dperp = 0
        self.cleared_original_line = False
        self.forward_distance = 0.0
        self.checkpoint_count = 0
        self.search_start_time = 0
        self.track_east = 0.0
        self.track_south = 0.0
        self.track_west = 0.0
        self.track_north = 0.0
        self.turn_start_time = 0
        self.reverse_start_time = 0
        self.turn_last_heading = 0.0
        self.turn_progress = 0.0
        self.turn_required = 0.0
        self.east_outbound_distance = 0.0


    def stop(self):
        self.left_sp.value = 0
        self.right_sp.value = 0
        self.l_go.value = False
        self.r_go.value = False
        self.imu_go.value = False
        self.sensor_odd.low()
        self.sensor_even.low()
        

    def fault(self, reason):
        print("Fault:", reason)
        self.stop()
        self.line_go.value = False
        self.lane_go.value = False
        self.state = S31_FAULT

    def run(self):

        while True:
            
            # Active-low bump: an unexpected contact stops the sequence.
                if (self.bump.value() == 0 and self.state != S9_MOVE_TO_WALL
                        and self.state != S10_TURN_SOUTH and self.state != S31_FAULT
                        and self.state != S0_IDLE and self.state != S15_DRIVE_EAST
                        and self.state != S16_REVERSE):
                    self.fault("Unexpected bump")
                    yield self.state
                    continue            
                
                if self.state == S0_IDLE:
                #ordinary F line following

                    if self.lane_go.value:
                        #if M is pressed and lane following is triggered
                        #turn on sensors
                        self.sensor_odd.high()
                        self.sensor_even.high()

                        #trigger line following
                        self.track_east = self.imu_data.value.heading()
                        self.track_south = (self.track_east + self.heading_cw_sign * pi / 2) % (2 * pi)
                        self.track_west = (self.track_east + pi) % (2 * pi)
                        self.track_north = (self.track_east - self.heading_cw_sign * pi / 2) % (2 * pi)
                        self.lane_done.value = False
                        self.line_go.value = True
                        self.forward_distance = 0.0
                        self.left_omega_measured.value = 0.0
                        self.right_omega_measured.value = 0.0
                        self.last_update_time = ticks_us()
                        print("State 1: Follow starting line for 200mm")
                        self.state = S1_FOLLOW_START

                    elif self.line_go.value:
                        #existing f command
                        self.sensor_odd.high()
                        self.sensor_even.high()
                        self.line_control()


                elif self.state == S1_FOLLOW_START:
                    if not self.lane_go.value:
                        self.fault("Sequence stopped")
                    else:
                        self.update_forward_distance()
                        if self.forward_distance >= self.start_distance_m:
                            self.begin_departure()
                            print("State 2: departing")
                            self.state = S2_DEPART
                        else:
                            #weights, total = self.line_total()
                            #print("S1 total:", total)

                            self.line_control()
                            if not self.line_go.value:
                                self.fault("Starting line lost or calibration invalid")


                elif self.state == S2_DEPART:
                    #turn left until lateral estimate reached 0.1
                    
                    #turn off if user input 
                    if not self.lane_go.value:
                        self.fault("Sequence stopped")

                    else:
                        self.update_dperp()
                        
                        #print("heading:", self.imu_data.value.heading(), "dperp:", self.dperp)
                        #sigma*omega0
                        weights, total = self.line_total()
                        if total is None:
                            self.fault("Invalid line calibration")
                        else:
                            if total < self.white_total_max:
                                self.cleared_original_line = True
                                
                            self.run_yaw_rate_control(self.direction * self.yaw_rate_sp.value)
                            if (-self.direction * self.dperp) >= self.departure_left_m:
                                print("State 3: finding target line")
                                self.state = S3_FIND_TARGET



                elif self.state == S3_FIND_TARGET:
                    # State 3: right yaw-rate feedback; see white before target.
                    
                    #turn off if user input
                    if not self.lane_go.value:
                        self.fault("Sequence stopped")

                    
                    else:
                        self.update_dperp()
                        weights, total = self.line_total()
                        #print(total)
                        #print("weights:", weights, "total:", total)

                        if total is None:
                            self.fault("Invalid line calibration")
                        else:
                            self.run_yaw_rate_control(-self.direction * self.find_target_yaw)
                            if total < self.lane_white_max:
                                self.cleared_original_line = True
                                #print("Cleared line")

                            elif self.cleared_original_line and total >= self.line_total_min:
                                print("State 4: target line found")
                                self.imu_go.value = False
                                self.state = S4_FOLLOW_NEW

                elif self.state == S4_FOLLOW_NEW:
                    # State 4: follow new line
                    
                    
                    #turn off if user input
                    if not self.lane_go.value:
                        self.fault("Sequence stoppped")

                    else:
                        #line sensors are following
                        self.checkpoint_count = 0
                        self.line_control()
                        if not self.line_go.value:
                            self.fault("New line lost or calibration invalid")
                        else:
                            self.forward_distance = 0.0
                            self.last_update_time = ticks_us()
                            print("State 5: following line for 100mm")
                            self.state = S5_FOLLOW_LINE


                elif self.state == S5_FOLLOW_LINE:
                    # Follow the line normally for 100mm

                    if not self.lane_go.value:
                        self.fault("Sequence stopped")

                    else:
                            self.update_forward_distance()
                            if self.forward_distance >= self.normal_follow_distance_m:
                                print("State 6: following with line on right")
                                self.state = S6_FOLLOW_LEFT
                            else:
                                self.line_control()
                                if not self.line_go.value:
                                    self.fault("Line lost or calibration invalid")
                    
                elif self.state == S6_FOLLOW_LEFT:
                    # Follow with the line on the right until white is detected.

                    if not self.lane_go.value:
                        self.fault("Sequence stopped")

                    else:
                        weights, total = self.line_total()


                        if total is None:
                            self.fault("Invalid line calibration")

                        elif total < self.white_total_max:
                            print("State 7: white detected, entering garage")

                            self.forward_distance = 0.0
                            self.last_update_time = ticks_us()

                            # Drive straight into the garage.
                            self.left_sp.value = self.base_speed.value
                            self.right_sp.value = self.base_speed.value

                            self.state = S7_ENTER_GARAGE

                        else:
                            # Keep following with the line toward the right.
                            #self.line_control(self.right_line_setpoint_mm, weights, )
                            self.line_control(self.right_line_setpoint_mm, weights=weights, speed=self.half_heart_speed,
                                               kp=self.heart_kp, correction_fraction=self.slalom_correction_fraction)
                            if not self.line_go.value:
                                self.fault("Line lost or calibration invalid")
                
                elif self.state == S7_ENTER_GARAGE:
                    # Drive straight using equal wheel-speed setpoints, no line control.
                    if not self.lane_go.value:
                        self.fault("Sequence stopped")
                    else:
                        self.update_forward_distance()
                        if self.forward_distance >= self.garage_distance_m:
                            print("Garage distance reached; state 8: turn west")
                            self.turn_last_heading = self.imu_data.value.heading()
                            self.turn_progress = 0.0
                            self.turn_start_time = ticks_us()
                            # Clockwise travel to the fixed west heading, with wraparound.
                            self.turn_required = (self.heading_cw_sign *
                                (self.track_west - self.turn_last_heading)) % (2 * pi)
                            # Accept a small error on either side without a full rotation.
                            if self.turn_required > 2 * pi - self.heading_tolerance:
                                self.turn_required = 0.0
                            self.state = S8_TURN_WEST
                        else:
                            self.left_sp.value = self.base_speed.value
                            self.right_sp.value = self.base_speed.value
                            self.l_go.value = True
                            self.r_go.value = True


                elif self.state == S8_TURN_WEST:
                    if not self.lane_go.value:
                        self.fault("Sequence stopped")
                    elif ticks_diff(ticks_us(), self.turn_start_time) >= self.turn_timeout_us:
                        self.fault("West turn timed out")
                    else:
                        heading = self.imu_data.value.heading()
                        delta = (heading - self.turn_last_heading + pi) % (2 * pi) - pi
                        self.turn_last_heading = heading
                        self.turn_progress += self.heading_cw_sign * delta
                        if self.turn_progress >= self.turn_required - self.heading_tolerance:
                            print("West reached; State 9: Moving to wall")
                            self.left_sp.value = self.wall_speed
                            self.right_sp.value = self.wall_speed
                            self.state = S9_MOVE_TO_WALL
                        else:
                            # Slow down near west to reduce overshoot.
                            remaining = self.turn_required - self.turn_progress
                            if remaining <= self.west_slow_angle:
                                self.ramp_turn_setpoints(3.0, 1.0)
                            else:
                                self.ramp_turn_setpoints(6.0, 1.0)
                            self.l_go.value = True
                            self.r_go.value = True

                elif self.state == S9_MOVE_TO_WALL:
                    # Blind forward drive: no line following.
                    if not self.lane_go.value:
                        self.fault("Sequence stopped")
                    elif self.bump.value() == 0:
                        print("Wall reached; State 10: reverse turn south")
                        self.turn_last_heading = self.imu_data.value.heading()
                        self.turn_progress = 0.0
                        self.turn_start_time = ticks_us()
                        # South is counterclockwise from west on this track.
                        self.turn_required = (self.heading_cw_sign *
                            (self.track_south - self.turn_last_heading)) % (2 * pi)
                        if self.turn_required > 2 * pi - self.heading_tolerance:
                            self.turn_required = 0.0
                        self.left_sp.value = 0.0
                        self.right_sp.value = 0.0
                        self.state = S10_TURN_SOUTH
                    else:
                        # Drive toward the wall while holding the saved west heading.
                        self.follow_heading(self.track_west, self.wall_speed)


                elif self.state == S10_TURN_SOUTH:
                    if not self.lane_go.value:
                        self.fault("Sequence stopped")

                    elif ticks_diff(ticks_us(), self.turn_start_time) >= self.turn_timeout_us:
                        self.fault("South turn timed out")

                    else:
                        heading = self.imu_data.value.heading()

                        # Shortest signed difference between south and current heading.
                        heading_error = (
                            self.track_south - heading + pi
                        ) % (2 * pi) - pi

                        if abs(heading_error) <= self.heading_tolerance:
                            # Stop if the bumper is still held against the wall.
                            if self.bump.value() == 0:
                                self.fault("Bumper still pressed after south turn")

                            else:
                                print("South reached; State 11: finding line")

                                # Continue south immediately.
                                self.follow_heading(self.track_south, self.wall_speed)
                                self.state = S11_FIND_LINE

                        else:
                            self.left_sp.value = -self.south_fast_reverse
                            self.right_sp.value = -self.south_slow_reverse
                            self.l_go.value = True
                            self.r_go.value = True


                elif self.state == S11_FIND_LINE:
                    if not self.lane_go.value:
                        self.fault("Sequence stopped")
                    else:
                        weights, total = self.line_total()
                        if total is None:
                            self.fault("Invalid line calibration")
                        elif total >= self.line_total_min:
                            print("State 12: line found, following to black bar")
                            self.bar_count = 0
                            self.state = S12_FOLLOW_TO_BAR
                        else:
                            self.follow_heading(self.track_south, self.wall_speed)


                elif self.state == S12_FOLLOW_TO_BAR:
                    # Follow south until the black crossbar is detected.

                    if not self.lane_go.value:
                        self.fault("Sequence stopped")

                    else:
                        weights, total = self.line_total()

                        if total is None:
                            self.fault("Invalid line calibration")

                        else:
                            if total >= self.bar_total_min:
                                self.bar_count += 1
                            else:
                                self.bar_count = 0

                            if self.bar_count >= self.bar_samples:
                                print("State 13: centering intersection")

                                # Start measuring the 50 mm movement.
                                self.forward_distance = 0.0
                                self.last_update_time = ticks_us()

                                # Begin moving south immediately.
                                self.follow_heading(
                                    self.track_south,
                                    self.wall_speed
                                )

                                self.state = S13_CENTER_INTERSECTION

                            else:
                                self.follow_heading(self.track_south, self.wall_speed)


                elif self.state == S13_CENTER_INTERSECTION:
                    # Move forward 50 mm after detecting the bar.

                    if not self.lane_go.value:
                        self.fault("Sequence stopped")

                    else:
                        self.update_forward_distance()

                        if self.forward_distance >= self.intersection_center_m:
                            print("State 14: turning east")

                            # Set up the IMU turn.
                            self.turn_last_heading = self.imu_data.value.heading()
                            self.turn_progress = 0.0
                            self.turn_start_time = ticks_us()

                            # Counterclockwise distance to the saved east heading.
                            self.turn_required = (
                                -self.heading_cw_sign
                                * (self.track_east - self.turn_last_heading)
                            ) % (2 * pi)

                            if self.turn_required > 2 * pi - self.heading_tolerance:
                                self.turn_required = 0.0

                            self.state = S14_TURN_EAST

                        else:
                            self.follow_heading(
                                self.track_south,
                                self.wall_speed
                            )


                elif self.state == S14_TURN_EAST:
                    # Turn toward the saved east heading using the IMU.

                    if not self.lane_go.value:
                        self.fault("Sequence stopped")

                    elif ticks_diff(
                        ticks_us(), self.turn_start_time
                    ) >= self.turn_timeout_us:
                        self.fault("East turn timed out")

                    else:
                        heading = self.imu_data.value.heading()

                        delta = (
                            heading - self.turn_last_heading + pi
                        ) % (2 * pi) - pi

                        self.turn_last_heading = heading
                        self.turn_progress -= self.heading_cw_sign * delta

                        if (
                            self.turn_progress
                            >= self.turn_required - self.heading_tolerance
                        ):
                            print("State 15: heading east")


                            self.forward_distance = 0.0
                            self.last_update_time = ticks_us()

                            self.follow_heading(
                                self.track_east,
                                self.wall_speed
                            )

                            self.state = S15_DRIVE_EAST

                        else:
                            self.ramp_turn_setpoints(
                                self.east_arc_inner_speed, self.east_arc_outer_speed)

                            self.l_go.value = True
                            self.r_go.value = True



                elif self.state == S15_DRIVE_EAST:
                    if not self.lane_go.value:
                        self.fault("Sequence stopped")
                    else:
                        self.update_forward_distance()
                        if self.forward_distance >= self.east_distance_m:
                            print("State 16: reverse west")
                            self.east_outbound_distance = self.forward_distance
                            self.forward_distance = 0.0
                            self.last_update_time = ticks_us()
                            self.reverse_on_heading(self.track_east, self.reverse_speed)
                            self.state = S16_REVERSE
                        else:
                            self.follow_heading(self.track_east, self.wall_speed)

                elif self.state == S16_REVERSE:
                    # Back up the distance traveled east while facing east.
                    if not self.lane_go.value:
                        self.fault("Sequence stopped")
                    else:
                        self.update_forward_distance()
                        if self.forward_distance <= -max(0.0, self.east_outbound_distance - self.reverse_stop_early_m):
                            print("State 17: turn south")
                            self.turn_last_heading = self.imu_data.value.heading()
                            self.turn_progress = 0.0
                            self.turn_start_time = ticks_us()
                            # From east, south is clockwise.
                            self.turn_required = (self.heading_cw_sign *
                                (self.track_south - self.turn_last_heading)) % (2 * pi)
                            if self.turn_required > 2 * pi - self.heading_tolerance:
                                self.turn_required = 0.0
                            self.state = S17_TURN_SOUTH
                        else:
                            self.reverse_on_heading(self.track_east, self.reverse_speed)

                elif self.state == S17_TURN_SOUTH:
                    if not self.lane_go.value:
                        self.fault("Sequence stopped")
                    elif ticks_diff(ticks_us(), self.turn_start_time) >= self.turn_timeout_us:
                        self.fault("South turn timed out")
                    else:
                        heading = self.imu_data.value.heading()
                        delta = (heading - self.turn_last_heading + pi) % (2 * pi) - pi
                        self.turn_last_heading = heading
                        self.turn_progress += self.heading_cw_sign * delta
                        if self.turn_progress >= self.turn_required - self.heading_tolerance:
                            print("State 18: finding south line")
                            self.forward_distance = 0.0
                            self.last_update_time = ticks_us()
                            self.search_start_time = ticks_us()
                            self.follow_heading(self.track_south, self.wall_speed)
                            self.state = S18_FIND_SOUTH_LINE
                        else:
                            self.ramp_turn_setpoints(
                                self.turnaround_speed, -self.turnaround_speed)
                            self.l_go.value = True
                            self.r_go.value = True

                elif self.state == S18_FIND_SOUTH_LINE:
                    self.update_forward_distance()
                    if not self.lane_go.value:
                        self.fault("Sequence stopped")
                    elif ticks_diff(ticks_us(), self.search_start_time) >= self.east_line_search_us:
                        self.fault("South line not found")
                    else:
                        weights, total = self.line_total()
                        if total is None:
                            self.fault("Invalid line calibration")
                        elif total >= self.line_total_min:
                            print("State 19: follow south line")
                            self.line_control(weights=weights, speed=self.wall_speed)
                            self.state = S19_FOLLOW_SOUTH
                        else:
                            self.follow_heading(self.track_south, self.wall_speed)

                elif self.state == S19_FOLLOW_SOUTH:
                    self.update_forward_distance()
                    if not self.lane_go.value:
                        self.fault("Sequence stopped")
                    else:
                        weights, total = self.line_total()
                        if total is None:
                            self.fault("Invalid line calibration")
                        elif total < self.white_total_max and self.forward_distance < self.south_min_follow_m:
                            # Keep heading south across an early white patch or gap.
                            self.follow_heading(self.track_south, self.wall_speed)
                        elif total < self.white_total_max:
                            print("State 20: centering intersection")
                            self.forward_distance = 0.0
                            self.last_update_time = ticks_us()
                            self.follow_heading(self.track_south, self.wall_speed)
                            self.state = S20_CENTER_INTERSECTION
                        else:
                            self.line_control(weights=weights, speed=self.wall_speed)

                elif self.state == S20_CENTER_INTERSECTION:
                    if not self.lane_go.value:
                        self.fault("Sequence stopped")
                    else:
                        self.update_forward_distance()
                        if self.forward_distance >= self.second_intersection_center_m:
                            print("State 21: turn west")
                            self.turn_last_heading = self.imu_data.value.heading()
                            self.turn_progress = 0.0
                            self.turn_start_time = ticks_us()
                            self.turn_required = (self.heading_cw_sign *
                                (self.track_west - self.turn_last_heading)) % (2 * pi)
                            if self.turn_required > 2 * pi - self.heading_tolerance:
                                self.turn_required = 0.0
                            self.state = S21_TURN_WEST
                        else:
                            self.follow_heading(self.track_south, self.wall_speed)

                elif self.state == S21_TURN_WEST:
                    if not self.lane_go.value:
                        self.fault("Sequence stopped")
                    elif ticks_diff(ticks_us(), self.turn_start_time) >= self.turn_timeout_us:
                        self.fault("West turn timed out")
                    else:
                        heading = self.imu_data.value.heading()
                        delta = (heading - self.turn_last_heading + pi) % (2 * pi) - pi
                        self.turn_last_heading = heading
                        self.turn_progress += self.heading_cw_sign * delta
                        if self.turn_progress >= self.turn_required - self.heading_tolerance:
                            print("State 22: finding circle")
                            self.search_start_time = ticks_us()
                            self.follow_heading(self.track_west, self.wall_speed)
                            self.state = S22_FIND_CIRCLE
                        else:
                            self.ramp_turn_setpoints(
                                self.turnaround_speed, -self.turnaround_speed)
                            self.l_go.value = True
                            self.r_go.value = True

                elif self.state == S22_FIND_CIRCLE:
                    if not self.lane_go.value:
                        self.fault("Sequence stopped")
                    elif ticks_diff(ticks_us(), self.search_start_time) >= self.east_line_search_us:
                        self.fault("Circle line not found")
                    else:
                        weights, total = self.line_total()
                        if total is None:
                            self.fault("Invalid line calibration")
                        elif total >= self.line_total_min:
                            print("State 23: circle toward east")
                            self.line_control(weights=weights, speed=self.wall_speed)
                            self.state = S23_CIRCLE_TO_EAST
                        else:
                            self.follow_heading(self.track_west, self.wall_speed)

                elif self.state == S23_CIRCLE_TO_EAST or self.state == S24_CIRCLE_TO_WEST:
                    if not self.lane_go.value:
                        self.fault("Sequence stopped")
                    else:
                        weights, total = self.line_total()
                        if total is None:
                            self.fault("Invalid line calibration")
                        elif total < self.white_total_max:
                            self.fault("Circle line lost")
                        else:
                            heading = self.imu_data.value.heading()
                            if self.state == S23_CIRCLE_TO_EAST:
                                error = (heading - self.track_east + pi) % (2 * pi) - pi
                                if abs(error) <= self.circle_heading_tolerance:
                                    print("State 24: circle toward west")
                                    self.state = S24_CIRCLE_TO_WEST
                            else:
                                error = (heading - self.track_west + pi) % (2 * pi) - pi
                                if abs(error) <= self.circle_heading_tolerance:
                                    print("State 25: finding final line")
                                    self.cleared_original_line = False
                                    self.search_start_time = ticks_us()
                                    self.follow_heading(self.track_west, self.wall_speed)
                                    self.state = S25_FIND_FINAL_LINE
                            if self.state != S25_FIND_FINAL_LINE:
                                self.line_control(weights=weights, speed=self.wall_speed)

                elif self.state == S25_FIND_FINAL_LINE:
                    if not self.lane_go.value:
                        self.fault("Sequence stopped")
                    elif ticks_diff(ticks_us(), self.search_start_time) >= self.east_line_search_us:
                        self.fault("Final line not found")
                    else:
                        weights, total = self.line_total()
                        if total is None:
                            self.fault("Invalid line calibration")
                        else:
                            if total < self.white_total_max:
                                self.cleared_original_line = True
                            if self.cleared_original_line and total >= self.line_total_min:
                                print("State 26: following slalom")
                                self.forward_distance = 0.0
                                self.last_update_time = ticks_us()
                                self.line_control(weights=weights, speed=self.slalom_speed,
                                                  kp=self.slalom_kp,
                                                  correction_fraction=self.slalom_correction_fraction)
                                self.state = S26_FOLLOW_SLALOM
                            else:
                                self.follow_heading(self.track_west, self.wall_speed)

                elif self.state == S26_FOLLOW_SLALOM:
                    if not self.lane_go.value:
                        self.fault("Sequence stopped")
                    else:
                        self.update_forward_distance()
                        weights, total = self.line_total()
                        if total is None:
                            self.fault("Invalid line calibration")
                        elif total < self.white_total_max:
                            self.fault("Slalom line lost before half heart")
                        elif self.forward_distance >= self.slalom_distance_m:
                            print("State 27: half heart")
                            self.line_control(weights=weights, speed=self.half_heart_speed)
                            self.state = S27_HALF_HEART
                        else:
                            self.line_control(weights=weights, speed=self.slalom_speed,
                                              kp=self.slalom_kp,
                                              correction_fraction=self.slalom_correction_fraction)

                elif self.state == S27_HALF_HEART:
                    if not self.lane_go.value:
                        self.fault("Sequence stopped")
                    else:
                        weights, total = self.line_total()
                        if total is None:
                            self.fault("Invalid line calibration")
                        elif total < self.white_total_max:
                            print("State 28: turn southeast")
                            self.turn_start_time = ticks_us()
                            self.state = S28_TURN_SOUTHEAST
                        else:
                            self.line_control(weights=weights, speed=self.half_heart_speed,
                                               kp=self.heart_kp, correction_fraction=self.slalom_correction_fraction)

                elif self.state == S28_TURN_SOUTHEAST:
                    if not self.lane_go.value:
                        self.fault("Sequence stopped")
                    elif ticks_diff(ticks_us(), self.turn_start_time) >= self.turn_timeout_us:
                        self.fault("Southeast turn timed out")
                    else:
                        target = (self.track_east + self.heading_cw_sign * self.northwest_angle) % (2 * pi)
                        heading = self.imu_data.value.heading()
                        error = (target - heading + pi) % (2 * pi) - pi
                        clockwise_error = error * self.heading_cw_sign
                        if abs(error) <= self.heading_tolerance:
                            print("State 29: reverse northwest")
                            self.forward_distance = 0.0
                            self.last_update_time = ticks_us()
                            self.reverse_on_heading(target, self.northwest_reverse_speed)
                            self.state = S29_REVERSE_NORTHWEST
                        else:
                            if clockwise_error > 0:
                                self.left_sp.value = self.turnaround_speed
                                self.right_sp.value = -self.turnaround_speed
                            else:
                                self.left_sp.value = -self.turnaround_speed
                                self.right_sp.value = self.turnaround_speed
                            self.l_go.value = True
                            self.r_go.value = True

                elif self.state == S29_REVERSE_NORTHWEST:
                    if not self.lane_go.value:
                        self.fault("Sequence stopped")
                    else:
                        self.update_forward_distance()
                        if self.forward_distance <= -self.northwest_distance_m:
                            print("Northwest distance reached; stopping")
                            self.stop()
                            self.line_go.value = False
                            self.lane_go.value = False
                            self.lane_done.value = True
                            self.state = S30_STOP
                        else:
                            target = (self.track_east + self.heading_cw_sign * self.northwest_angle) % (2 * pi)
                            self.reverse_on_heading(target, self.northwest_reverse_speed)

                elif self.state == S30_STOP:
                    if self.lane_go.value:
                        self.state = S0_IDLE

                elif self.state == S31_FAULT:
                    # State 6 is a placeholder; M can start a new run.
                    self.state = S0_IDLE
                
                yield self.state

    def ramp_turn_setpoints(self, left_target, right_target):
        # Limit how quickly each wheel command changes during a turn.
        step = self.turn_setpoint_step
        left = self.left_sp.value
        right = self.right_sp.value
        self.left_sp.value = left + max(-step, min(step, left_target - left))
        self.right_sp.value = right + max(-step, min(step, right_target - right))

    def update_forward_distance(self):
        # Estimate forward distance from measured wheel speed.
        now = ticks_us()
        dt = ticks_diff(now, self.last_update_time) / 1000000
        self.last_update_time = now
        if 0 < dt <= 0.25:
            forward_speed = self.wheel_radius_m * (
                self.left_omega_measured.value + self.right_omega_measured.value) / 2
            self.forward_distance += forward_speed * dt



    def line_control(self, line_setpoint_mm = 0, weights = None, speed = None,
                     kp = None, correction_fraction = 0.5):        #follow line F trigger
            correction_limit = self.base_speed.value / 2
            calibration = self.calibration.value
            
            if speed is None:
                speed = self.base_speed.value
            correction_limit = speed * correction_fraction
            if kp is None:
                kp = self.line_kp.value
            calibration = self.calibration.value


            if calibration is None:
                print("no calibration loaded")
                self.line_go.value = False
                self.stop()
                return
                

            # Use the sensor sample from S6 when one is supplied.
            if weights is None:
                readings = self.read_values()
                weights = []


                for i in range(len(readings)):
                    white = calibration["white"][i]
                    black = calibration["black"][i]
                    span = black - white

                    if span <= 0:
                        print("invalid line calibration")
                        self.line_go.value = False
                        self.stop()
                        return

                    weight = (readings[i] - white) / span

                    if weight < 0:
                        weight = 0
                    elif weight > 1:
                        weight = 1

                    weights.append(weight)


            total = sum(weights)
            # Lost line: stop safely.
            if total < self.white_total_max:
                #print("line lost: total = {}".format(total))
                self.line_go.value = False
                self.stop()
                return


            centroid_mm = 0
            for i in range(len(weights)):
                centroid_mm += self.positions[i] * weights[i]
            centroid_mm /= total

            # PC centroid logger: one numeric value per line-task update.
            #print(centroid_mm)

            # Units: line_kp is (rad/s)/mm.
            correction = kp * (centroid_mm - line_setpoint_mm)

            if correction > correction_limit:
                correction = correction_limit 
            elif correction < -correction_limit:
                correction = -correction_limit 

            self.left_sp.value = speed - correction
            self.right_sp.value = speed + correction

            # Let the motor tasks begin/continue continuous control.
            self.l_go.value = True
            self.r_go.value = True



    def run_yaw_rate_control(self, yaw_rate_sp):
        #use imu rate data to make left/right wheel turns
        

        imu = self.imu_data.value


        yaw_rate = imu.yaw_rate() #get current yaw rate
        error = yaw_rate_sp - yaw_rate #find error
        correction = self.yaw_kp.value * error #get correction

        #get the request
        left_request = self.base_speed.value - correction
        right_request = self.base_speed.value + correction

        #saturation
        if left_request > self.wheel_sp_limit:
            left_request = self.wheel_sp_limit
        elif left_request < -self.wheel_sp_limit:
            left_request = -self.wheel_sp_limit

        if right_request > self.wheel_sp_limit:
            right_request = self.wheel_sp_limit
        elif right_request < -self.wheel_sp_limit:
            right_request = -self.wheel_sp_limit

        #set new value
        self.left_sp.value = left_request
        self.right_sp.value = right_request

        #print(f"Left = {left_request}, Right = {right_request}")


        # The existing inner wheel PI controllers remain active.
        self.l_go.value = True
        self.r_go.value = True



#for lane control


    def line_total(self):
        calibration = self.calibration.value

        if calibration is None:
            return None, None

        readings = self.read_values()
        weights = self.weights
        total = 0.0

        for i in range(len(readings)):
            white = calibration["white"][i]
            black = calibration["black"][i]
            span = black - white

            if span <= 0:
                return None, None

            weight = (readings[i] - white) / span

            if weight < 0:
                weight = 0
            elif weight > 1:
                weight = 1

            weights[i] = weight
            total += weight

        return weights, total


    def all_black(self, total):
            #true if all black
            if total is None:
                return False
            elif total < self.black_total_min:
                return False
            else:
                return True


    def update_dperp(self):
        #estimate position
        imu = self.imu_data.value
        if imu is None:
            return False

        now = ticks_us()
        dt = ticks_diff(now, self.last_update_time) / 1000000
        self.last_update_time = now
        if dt <= 0 or dt > 0.25:
            return True

        psi = (imu.heading() - self.heading_start + pi) % (2 * pi) - pi
        
        forward_speed = self.wheel_radius_m * (
            self.left_omega_measured.value + self.right_omega_measured.value) / 2
        self.dperp += forward_speed * sin(psi) * dt
        return True






    def begin_departure(self):
        imu = self.imu_data.value
        now = ticks_us()
        self.heading_start = imu.heading()
        self.dperp = 0
        self.last_update_time = now
        self.cleared_original_line = False
        self.imu_go.value = True
        return True

    def follow_heading(self, target_heading, forward_speed):
        # Positive heading error means the target is clockwise.
        imu = self.imu_data.value
        heading = imu.heading()

        # Wrap the error so it stays between -pi and +pi.
        heading_error = (target_heading - heading + pi) % (2 * pi) - pi

        # Convert to a clockwise-positive error using your existing setting.
        heading_error *= self.heading_cw_sign

        # Heading proportional gain: tune on the robot.
        heading_kp = 4.0
        correction = heading_kp * heading_error

        # Limit correction so both wheels keep moving forward.
        correction_limit = forward_speed / 2

        if correction > correction_limit:
            correction = correction_limit
        elif correction < -correction_limit:
            correction = -correction_limit

        # Positive correction turns clockwise: left wheel moves faster.
        self.left_sp.value = forward_speed + correction
        self.right_sp.value = forward_speed - correction

        self.l_go.value = True
        self.r_go.value = True

    def reverse_on_heading(self, target_heading, speed):
        heading = self.imu_data.value.heading()
        error = (target_heading - heading + pi) % (2 * pi) - pi
        correction = 4.0 * error * self.heading_cw_sign
        limit = speed / 2
        correction = max(-limit, min(limit, correction))
        self.ramp_turn_setpoints(-speed + correction, -speed - correction)
        self.l_go.value = True
        self.r_go.value = True
