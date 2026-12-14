from DrivingInterface.drive_controller import DrivingController

class DrivingClient(DrivingController):
    def __init__(self):
        # =========================================================== #
        #  Area for member variables =============================== #
        # =========================================================== #
        # Editing area starts from here
        #

        self.is_debug = False

        # api or keyboard
        self.enable_api_control = True # True(Controlled by code) /False(Controlled by keyboard)
        self.straight_speed = 115.0
        self.corner_speed = 35.0
        self.curve_speed_gain = 2.5
        self.speed_preview_segments = 10
        self.segment_length = 10.0
        self.planned_deceleration = 2.4
        self.braking_response_time = 0.3
        self.steering_angle_scale = 45.0
        self.lane_angle_gain = 4.0
        self.avoid_distance = 55.0
        self.obstacle_clearance = 3.25
        self.avoid_speed = 55.0
        self.avoid_commit_distance = 18.0
        self.previous_avoid_lane = None
        self.recovery_speed = 3.0
        self.stuck_limit = 15
        self.reverse_duration = 10
        self.stuck_ticks = 0
        self.reverse_ticks = 0
        super().set_enable_api_control(self.enable_api_control)

        #
        # Editing area ends
        # ==========================================================#
        super().__init__()

    def control_driving(self, car_controls, sensing_info):

        # =========================================================== #
        # Area for writing code about driving rule ================= #
        # =========================================================== #
        # Editing area starts from here
        #

        if self.is_debug:
            print("=========================================================")
            print("[MyCar] to middle: {}".format(sensing_info.to_middle))

            print("[MyCar] collided: {}".format(sensing_info.collided))
            print("[MyCar] car speed: {} km/h".format(sensing_info.speed))

            print("[MyCar] is moving forward: {}".format(sensing_info.moving_forward))
            print("[MyCar] moving angle: {}".format(sensing_info.moving_angle))
            print("[MyCar] lap_progress: {}".format(sensing_info.lap_progress))

            print("[MyCar] track_forward_angles: {}".format(sensing_info.track_forward_angles))
            print("[MyCar] track_forward_obstacles: {}".format(sensing_info.track_forward_obstacles))
            print("[MyCar] opponent_cars_info: {}".format(sensing_info.opponent_cars_info))
            print("[MyCar] distance_to_way_points: {}".format(sensing_info.distance_to_way_points))
            print("=========================================================")

        ###########################################################################

        clamp = lambda value, lower, upper: max(lower, min(upper, value))
        speed = abs(sensing_info.speed)
        lateral = sensing_info.to_middle
        angles = sensing_info.track_forward_angles
        heading = angles[min(int(speed / 45), len(angles) - 1)] if angles else 0.0
        target_speed = self.preview_speed(speed, angles)

        target_lane = 0.0
        obstacles = [obstacle for obstacle in sensing_info.track_forward_obstacles
                     if 0 <= obstacle['dist'] <= self.avoid_distance]
        if obstacles:
            lane_limit = max(0.0, self.half_road_limit - self.obstacle_clearance)
            candidates = [0.0, clamp(lateral, -lane_limit, lane_limit)]
            for obstacle in obstacles:
                center = obstacle['to_middle']
                candidates.extend((clamp(center - self.obstacle_clearance, -lane_limit, lane_limit),
                                   clamp(center + self.obstacle_clearance, -lane_limit, lane_limit)))

            # Keep the chosen passing side while the nearest obstacle is close.
            nearest = min(obstacles, key=lambda obstacle: obstacle['dist'])
            center = nearest['to_middle']
            previous_lane = self.previous_avoid_lane
            close_obstacles = [obstacle for obstacle in obstacles
                               if obstacle['dist'] <= self.avoid_commit_distance]

            def clears_close_obstacles(lane):
                return all(abs(lane - obstacle['to_middle']) >= self.obstacle_clearance
                           for obstacle in close_obstacles)

            if (nearest['dist'] <= self.avoid_commit_distance and previous_lane is not None
                    and clears_close_obstacles(previous_lane)
                    and (abs(lateral - center) < self.obstacle_clearance
                         or abs(center) < self.obstacle_clearance)):
                side = 1 if previous_lane > center else -1
                candidates.append(previous_lane)
                candidates = [lane for lane in candidates
                              if (lane - center) * side >= self.obstacle_clearance
                              and clears_close_obstacles(lane)]

            def lane_cost(lane):
                risk = sum(max(0.0, self.obstacle_clearance - abs(lane - obstacle['to_middle']))
                           / (1.0 + obstacle['dist'] / 15.0) for obstacle in obstacles)
                return risk, abs(lane - lateral) + 0.35 * abs(lane)

            target_lane = min(candidates, key=lane_cost)
            if abs(target_lane) > 0.0 or lane_cost(target_lane)[0] > 0.0:
                target_speed = min(target_speed, self.avoid_speed)
        self.previous_avoid_lane = target_lane if obstacles else None

        lane_angle = clamp((target_lane - lateral) * self.lane_angle_gain, -35.0, 35.0)
        steering = (heading + lane_angle - sensing_info.moving_angle) / self.steering_angle_scale
        speed_error = target_speed - speed
        throttle = max(0.0, speed_error / 15.0)
        brake = max(0.0, -speed_error / 20.0)

        if speed < self.recovery_speed and self.reverse_ticks == 0:
            self.stuck_ticks += 1
        else:
            self.stuck_ticks = 0
        if self.stuck_ticks >= self.stuck_limit:
            self.reverse_ticks = self.reverse_duration
            self.stuck_ticks = 0
        if self.reverse_ticks > 0:
            self.reverse_ticks -= 1
            self.previous_avoid_lane = None
            steering, throttle, brake = -steering, -0.65, 0.0

        car_controls.steering = clamp(steering, -1.0, 1.0)
        car_controls.throttle = clamp(throttle, -1.0, 1.0)
        car_controls.brake = clamp(brake, 0.0, 1.0)

        if self.is_debug:
            print("[MyCar] steering:{}, throttle:{}, brake:{}"\
                  .format(car_controls.steering, car_controls.throttle, car_controls.brake))

        #
        # Editing area ends
        # ==========================================================#
        return car_controls

    def preview_speed(self, speed, angles):
        # The reported angles share a reference. Differences give each segment's turn.
        previous_angle = 0.0
        target_squared = (self.straight_speed / 3.6) ** 2
        response_distance = (speed / 3.6) * self.braking_response_time
        for index, angle in enumerate(angles[:self.speed_preview_segments]):
            turn = abs((angle - previous_angle + 180.0) % 360.0 - 180.0)
            previous_angle = angle
            corner_limit = max(self.corner_speed, self.straight_speed - self.curve_speed_gain * turn)
            distance = max(0.0, index * self.segment_length - response_distance)
            allowed_squared = (corner_limit / 3.6) ** 2 + 2.0 * self.planned_deceleration * distance
            target_squared = min(target_squared, allowed_squared)
        return 3.6 * target_squared ** 0.5


    # ============================
    # If you have NOT changed the <settings.json> file
    # ===> player_name = ""
    #
    # If you changed the <settings.json> file
    # ===> player_name = "My car name" (specified in the json file)  ex) Car1
    # ============================
    def set_player_name(self):
        player_name = ""
        return player_name


if __name__ == '__main__':
    print("[MyCar] Start Bot! (PYTHON)")

    client = DrivingClient()
    return_code = client.run()

    print("[MyCar] End Bot! (PYTHON)")

    exit(return_code)
