from vex import *
import math
import time
import numpy as np
from typing import List, Tuple

# *-------------------------------------------------------------------------*/
# *                                                                         */
# *    Copyright (c) Innovation First 2025-2025, All rights reserved.       */
# *                                                                         */
# *    Module:     CONS.py                                                  */
# *    Author:     Hassaan Mustafa                                          */
# *    Created:    25 December 2025                                         */
# *                                                                         */
# *    Revisions:                                                           */
# *                V1.00     TBD - Initial release                          */
# *                                                                         */
# *-------------------------------------------------------------------------*/


class HassaanEnum:
    '''Base class for all enumerated types'''
    value = 0
    name = ""

    def __init__(self, value, name):
        self.value = value
        self.name = name

    def __str__(self):
        return self.name

    def __repr__(self):
        return self.name
    
class Direction:
    '''The defined units for direction values.'''
    class Direction(HassaanEnum):
        pass
    RIGHT = Direction(0, "FORWARD")
    '''A direction unit that is defined as forward.'''
    LEFT = Direction(1, "REVERSE")
    '''A direction unit that is defined as backward.'''
    UNDEFINED = Direction(2, "UNDEFINED")
    '''A direction unit used when direction is not known.'''

RIGHT = Direction.RIGHT
'''A direction unit that is defined as forward.'''
LEFT = Direction.LEFT

class Init:

    """ ### Init: This class is used to initialize the robot's starting position with the following parameters:
        ## Arguments:
        - X: float - The starting X position of the robot (default: 0.0)
        - Y: float - The starting Y position of the robot (default: 0.0)
        - H: float - The starting heading of the robot in radians (default: 0.0)    
        ## Returns: 
        - An instance of the Init class (used to call the Initialize method)
        ### Example instantiation of the Init class:
        initialize = Init(0, 0, 0)\\
        initialize.Initialize()\\
        
        ### Initialize method takes 0 positional arguments
    
    """
    def __init__(self, X: float = 0.0, Y: float = 0.0, H: float = 0.0):
        self.X = X
        self.Y = Y
        self.H = H

    def Initialize(self):

        """ ### Initialize Method:\n
        This method initializes the robot's starting position with the following parameters:\n
        
        ## Arguments:\n
        - The Initialize method takes 0 positional arguments\n

        ## Returns\n
        - Sets the global variables X, Y, and H to the values provided during instantiation\n
        - Returns X, Y, Heading for the rest of the robotic subsystems to use\n

        ### Example call to the Initialize method:\n
        initialize.Initialize()\n
        """
        global X, Y, H, brain
        brain = Brain()
        brain.screen.clear_screen()
        brain.screen.set_cursor(1, 1)
        brain.screen.print("Initializing Program...")

        X = self.X
        Y = self.Y
        H = self.H

        
        return X, Y, H
    
    @staticmethod
    def Initialize_All( x: float, y: float, h: float, left_motors: MotorGroup | Motor, right_motors: MotorGroup | Motor , imu: Inertial, sensors: "Sensors | None" = None, Coordinates: List[Tuple[float, float, float]] = [(0.0, 0.0, 0.0)]):
        
        """ ### Initialize All Method:\n
        This method initializes the robot's starting position with the following parameters:\n
        
        ## Arguments:\n
        - The Initialize_All method takes 8 arguments \n

        ## Returns\n
        - Sets the global variables X, Y, and H to the values provided during instantiation\n
        - Returns X, Y, Heading for the rest of the robotic subsystems to use\n

        ### Example call to the Initialize method:\n
        initialize.Initialize()\n
        """

        global X, Y, H, brain

        initialize = Init(x, y, h)
        initialize.Initialize()
        if sensors:
            Drivetrain1 = Drivetrain(left_motors, right_motors, imu, sensors, 3.25, 12.0)
        else:
            raise ValueError

        def Odom():
            odometry = Odometry(Drivetrain1, 10, 12)
            odometry.Track_Position()

        def Movement():
            pid_controller = PID(Drivetrain1, 0.5, 0.4, 0.3, 3.0)
            Turn = Rotational_PID(Drivetrain1, 0.6, 0.5, 0.4, 2.0)

            if Coordinates:
                for x, y, h in Coordinates:
                    dx = x - X
                    dy = y - Y
                    distance_error = math.sqrt(dx**2 + dy**2)
                    pid_controller.Total_Y = 0
                    pid_controller.Drive(distance_error)
                    wait(1, SECONDS)
                    Turn.Rotate(h, 2)
            else: 
                raise ValueError


        thread1 = Thread(Odom)
        thread2 = Thread(Movement)




class Sensors: 

    """ ### Sensors: This class is used to instantiate a sensors object with the following parameters:
        - Vertical_Odometry_Pod: Rotation | None - The vertical odometry pod (optional)
        - Horizontal_Odometry_Pod: Rotation | None - The horizontal odometry pod (optional)
        
        ### Example instantiation of the Sensors class: 

        r1 = Rotation(Ports.PORT15)\\
        r2 = Rotation(Ports.PORT16)\\

        sensors = Sensors(Vertical_Odometry_Pod=r1, Horizontal_Odometry_Pod=r2)
    """    
    def __init__(self,Vertical_Odometry_Pod: Rotation | None = None, Horizontal_Odometry_Pod: Rotation | None = None):
        self.vt = Vertical_Odometry_Pod
        self.ht = Horizontal_Odometry_Pod


class Drivetrain:

    ''' ### Drivetrain: This class is used to instantiate a drivetrain object with the following parameters:
    
        - left_motors: MotorGroup | Motor - The left motors of the drivetrain
        - right_motors: MotorGroup | Motor - The right motors of the drivetrain
        - imu: Inertial - The inertial sensor of the drivetrain
        - sensors: Sensors | None - The sensors object containing odometry pods (optional)
        - wheel_diameter: float - The diameter of the wheels (default: 3.25)
        - track_width: float - The distance between the left and right wheels (default: 12.0)
        
        ### Example instantiation of the DriveTrain class: 

        imu = Inertial(Ports.PORT11)\\
        left_motor1 = Motor(Ports.PORT18)\\
        left_motor2 = Motor(Ports.PORT19)\\
        left_motor3 = Motor(Ports.PORT20, True)\\
        left_motors = MotorGroup(left_motor1, left_motor2, left_motor3)\\
        right_motor1 = Motor(Ports.PORT8, True)\\
        right_motor2 = Motor(Ports.PORT9, True)\\
        right_motor3 = Motor(Ports.PORT10)\\
        right_motors = MotorGroup(right_motor1, right_motor2, right_motor3)\\
        
        Drivetrain1 = Drivetrain(left_motors, right_motors, imu, sensors, 3.25, 12.0)
    '''

    def __init__(self,left_motors: MotorGroup | Motor, right_motors: MotorGroup | Motor , imu: Inertial, sensors: "Sensors | None" = None, wheel_diameter: float = 3.25, track_width: float = 12.0):
        self.left_motors = left_motors
        self.right_motors = right_motors
        self.imu = imu
        self.vt = sensors.vt if sensors else None
        self.ht = sensors.ht if sensors else None
        self.wheel_diameter = wheel_diameter
        self.track_width = track_width
        self.circumference = wheel_diameter * math.pi

        self.drivetrain = SmartDrive(self.left_motors, self.right_motors, self.imu, self.wheel_diameter, self.track_width)
            

    def set_velocity(self, velocity, unit):
        self.left_motors.set_velocity(velocity, unit)
        self.right_motors.set_velocity(velocity, unit)

    def prcn_Turn(self, Direction: Direction.Direction, Velocity, Turn_Angle):
        self.drivetrain.set_turn_velocity(Velocity, RPM)
        if Direction == RIGHT:
            self.drivetrain.turn_to_heading((self.drivetrain.heading() + Turn_Angle), DEGREES)
            if not self.drivetrain.heading() % Turn_Angle == 0:
                wait(0.5, SECONDS)
                self.drivetrain.turn_to_heading((round(self.drivetrain.heading() / 100) * Turn_Angle), DEGREES)
        elif Direction == LEFT:
            self.drivetrain.turn_to_heading((self.drivetrain.heading() - Turn_Angle), DEGREES)
            if not self.drivetrain.heading() % Turn_Angle == 0:
                wait(0.5, SECONDS)
                self.drivetrain.turn_to_heading((round(self.drivetrain.heading() / 100) * Turn_Angle), DEGREES)




                
class Odometry:

    """ ### Odometry: This class is used to track the position of the robot using odometry pods with the following parameters:
        - vofs: float - The vertical offset of the odometry pod from the robot's
        - hofs: float - The horizontal offset of the odometry pod from the robot's
        - DRIVETRAIN: Drivetrain - The drivetrain object containing the odometry pods

        ### Example instantiation of the Odometry class:\n
        odometry = Odometry(10, 12, Drivetrain1)\n

        ### Example call to track position:\n
        odometry.Track_Position() \n

        (Track Position takes 0 positional arguments) \n
    """
    def __init__(self, DRIVETRAIN: "Drivetrain", vofs: float | int = 5, hofs: float | int = 5):

        if DRIVETRAIN is None:
            raise ValueError("DRIVETRAIN cannot be None")
        self.vofs = vofs
        self.hofs = hofs
        self.DRIVETRAIN = DRIVETRAIN if DRIVETRAIN else None
        self.thw = DRIVETRAIN.ht if DRIVETRAIN else None
        self.tvw = DRIVETRAIN.vt if DRIVETRAIN else None
        self.imu = DRIVETRAIN.imu if DRIVETRAIN else None

    def Track_Position(self):
        
        """ ### Track Position Method: \n
        
        ## Arguments: \n
        - The Track Position Method takes 0 positional arguments \n

        ## Returns \n
        - Global Positional Tracking (GPT) for the rest of the Robtics Subsystems \n
        - Continually updates, in parallel, the respective local and global X, Y, Heading coordinates of the robot \n

        ### Example call to the Track Position Method: \n
        drivetrain1.Track_Position() \n

        ### IMPORTANT: All (X, Y) tracking is accounting for heading
        """

        global X, Y, H, brain
        if self.tvw and self.thw and self.imu:    
            self.tvw.reset_position()
            self.thw.reset_position()
            self.imu.reset_heading()
        else: 
            brain.screen.print("Error: No Odometry Pods Found")
            return

        self.Integral = 0.0

        self.previous_error = 0.0

        self.previous_time = time.time()
        self.pt = self.previous_time
        
        if self.tvw and self.thw:
            self.PMV = self.tvw.position(DEGREES)
            self.PMH = self.thw.position(DEGREES)
            self.PH = self.imu.heading()
        else: 
            brain.screen.print("Error: No Odometry Pods Found")
            return

        loop_cnt = 0

        while True:

            loop_cnt += 1

            brain.screen.set_cursor(1, 1)
            brain.screen.clear_screen()
            brain.screen.print("X:", round(X,3), "Y:", round(Y,3), "H:", round(math.degrees(H), 3))

                #---------------------------------- O D O M E T R Y ---------------------------------------#

            if self.tvw and self.thw and self.imu:
                self.Current_Movement_Vertical = self.tvw.position(DEGREES)
                self.Current_Movement_Horizontal = self.thw.position(DEGREES)
                self.Current_Heading = self.imu.heading()

            self.dV = self.Current_Movement_Vertical - self.PMV # Previous_Movement_Vertical
            self.dH = self.Current_Movement_Horizontal - self.PMH # Previous_Movement_Horizontal

            if self.dV > 180:
                self.dV -= 360
            elif self.dV < -180:
                self.dV += 360
            if self.dH > 180:
                self.dH -= 360
            elif self.dH < -180:
                self.dH += 360

            if self.DRIVETRAIN:    
                self.dV_raw = (self.dV / 360) * self.DRIVETRAIN.circumference # Distance the vertical pod has moved since last loop
                self.dH_raw = (self.dH / 360) * self.DRIVETRAIN.circumference
            self.delta_heading = (self.Current_Heading - self.PH + 540) % 360 - 180
            self.Theta = math.radians(self.delta_heading)
            self.dVc = self.dV_raw - (self.vofs * self.Theta)
            self.dHc = self.dH_raw - (self.hofs * self.Theta)

                    # If our robot turns at all, even a fraction of a fraction of a degree, this will calculate how much it turned / drifted
            self.aH = H + (self.Theta / 2)
            self.cos_h = math.cos(self.aH)
            self.sin_h = math.sin(self.aH)

            self.aVd = self.dVc * self.cos_h - self.dHc * self.sin_h  # aVd is the Absolute Vertical Delta
            self.aHd = self.dVc * self.sin_h + self.dHc * self.cos_h  # aHd is the Absolute Horizontal Delta

                        # Matrix multiplication for local [x] with [cos(), -sin()] and gives us the magnitude of the turning vector
                        # ------------------------------- [y] -----[sin(),  cos()] -----------------------------------------------
                        # with respect to the local and global coordinate systems respectively
                        # As well, it serves to convert between the local coordinate system of the robot with respect to itself to the global system 
                        # which acts with respect to the field

            X += self.aVd
            Y -= self.aHd
            H += self.Theta
            H = (H + math.pi) % (2 * math.pi) - math.pi

                        # Normalize heading
            if self.tvw and self.thw and self.imu:
                self.PMV = self.tvw.position(DEGREES)
                self.PMH = self.thw.position(DEGREES)
                self.PH = self.imu.heading()

    # Example instantiation of the DriveTrain class
# Every Motor is defiend seprately, 3 Left Motors, 3 Right Motors, Wheel Diameter, Track Width
  # Example PID drive call

class PID:

    """ ## PID - 
        This class is used to implement a PID controller for driving the robot to a setpoint using odometry pods with the following parameters:
        ## Arguments:
        - Drivetrain: Drivetrain | None - The drivetrain object containing the odometry pods
        - kP: float - The proportional gain
        - kI: float - The integral gain
        - kD: float - The derivative gain
        - tolerance: float - The acceptable error tolerance
        
        ## Returns: 
        - An instance of the PID class (used to call the Drive method with a setpoint)
        ### Example instantiation of the PID class:\n
        pid_controller = PID(Drivetrain1, 0.5, 0.4, 0.3, 3.0)\n

        ### Example call to drive to a setpoint:\n
        pid_controller.Drive(24.0)\n
        - Drive takes 1 positional argument: setpoint (float)

        ## IMPORTANT: This PID controller requires an odometry pod to be on the right of the robot
    """
    
    def __init__(self, Drivetrain: "Drivetrain | None" = None, kP: float = 0.0, kI: float = 0.0, kD: float = 0.0, tolerance: float = 0.0):
        
        self.isPIDeffed = False
        self.kP = kP
        self.kI = kI    
        self.kD = kD
        self.tolerance = tolerance
        if Drivetrain:
            self.left_motors = Drivetrain.left_motors
            self.right_motors = Drivetrain.right_motors
            self.drivetrain = Drivetrain
            self.lvt = Drivetrain.vt
            self.lht = Drivetrain.ht
        else:
            raise ValueError("Drivetrain cannot be None")
                
    def Output(self, error):
        self.Proportional = error
        self.Integral += self.Proportional * self.dt
        self.Derivative = (self.Proportional - self.previous_error) / self.dt
     
        max_speed = 12 # Motor velocity for general movement

        output = self.kP * self.Proportional + self.kI * self.Integral + self.kD * self.Derivative
        self.output = max(min(output, max_speed), -max_speed)
        return self.output
        
    def Drive(self, setpoint):

        """ ### Drive - 
        The Drive Method is used to drive the robot a certain distance specified by the parameter. 

        ## Arguments: 
        - setpoint: The distance the robot will drive

        ## Returns: 
        - An output for which the robot to drive for; continually updating it to match the error with the setpoint


        """
        global X, Y, H, brain

        if self.lvt and self.lht:    
            self.lvt.reset_position()
            self.lht.reset_position()
        else: 
            brain.screen.print("Error: No Odometry Pods Found")
            return

        self.Integral = 0.0

        self.previous_error = 0.0

        self.previous_time = time.time()
        self.pt = self.previous_time

        self.Total_Y = 0.0
        self.Total_X = 0.0
        
        if self.lvt and self.lht:
            self.PMV = self.lvt.position(DEGREES)
            self.PMH = self.lht.position(DEGREES)
        else: 
            brain.screen.print("Error: No Odometry Pods Found")
            return
        self.setpoint = setpoint
        self.error = self.setpoint

        # While Loop for PID control
        while self.error > self.tolerance:

            self.Current_Movement_Vertical = self.lvt.position(DEGREES)
            self.Current_Movement_Horizontal = self.lht.position(DEGREES)

            self.dV = self.Current_Movement_Vertical - self.PMV # Previous_Movement_Vertical
            self.dH = self.Current_Movement_Horizontal - self.PMH # Previous_Movement_Horizontal

            if self.dV > 180:
                self.dV -= 360
            elif self.dV < -180:
                self.dV += 360
            if self.dH > 180:
                self.dH -= 360
            elif self.dH < -180:
                self.dH += 360

            self.Y_MEASURE = (self.dV / 360) * self.drivetrain.circumference # Distance the vertical pod has moved since last loop
            self.X_MEASURE = (self.dH / 360) * self.drivetrain.circumference # Distance the horizontal pod has moved since last loop

            self.Total_Y += self.Y_MEASURE
            self.Total_X += self.X_MEASURE

            self.error = self.setpoint - self.Total_Y

            self.ct = time.time()
            self.dt = self.ct - self.pt
            if self.dt == 0:
                self.dt = 0.1

            self.Proportional = self.error
            self.Integral += self.Proportional * self.dt
            self.Derivative = (self.Proportional - self.previous_error) / self.dt
            #  Drive outputs
            max_speed = 12 # Motor velocity for general movement

            self.output1 = self.kP * self.Proportional + self.kI * self.Integral + self.kD * self.Derivative
            output = self.kP * self.Proportional + self.kI * self.Integral + self.kD * self.Derivative
            self.output = max(min(output, max_speed), -max_speed)

            direction = FORWARD if self.output >= 0 else REVERSE
            self.left_motors.spin(FORWARD, self.output, VOLT) # I'VE EDITED THE VEX.PY MODULE, LINE 475, TO INCLUDE VOLTAGEUNITS IN VELOCITY UNITS
            self.right_motors.spin(FORWARD, self.output, VOLT)

            self.previous_error = self.error
            self.pt = self.ct

            brain.screen.clear_screen()
            brain.screen.set_cursor(1,1)
            brain.screen.print("Distance Travelled", self.Total_Y, "error ", self.error)
            brain.screen.set_cursor(2,1)
            brain.screen.print("output ", self.output)
            brain.screen.set_cursor(3,1)
            brain.screen.print("Unclamped Output", self.output1)
                
            if self.lvt and self.lht:
                self.PMV = self.lvt.position(DEGREES)
                self.PMH = self.lht.position(DEGREES)
            else: 
                brain.screen.print("Error: No Odometry Pods Found")
                return

            if self.isPIDeffed == True:
                pursue = Pure_Pursuit(self.drivetrain, 1.0)
                pursue.Pursue((X, Y), (10, 10), (20, 20), 1.0)

            wait(100, MSEC)

class Rotational_PID:

    
    """ ## Rotational PID - 
        This class is used to implement a PID controller for driving the robot to a setpoint using odometry pods with the following parameters:
        ## Arguments:
        - Drivetrain: Drivetrain | None - The drivetrain object containing the odometry pods
        - kP: float - The proportional gain
        - kI: float - The integral gain
        - kD: float - The derivative gain
        - tolerance: float - The acceptable error tolerance
        
        ## Returns: 
        - An instance of the Rotational_PID class (used to call the Rotate method with a setpoint)
        ### Example instantiation of the Rotational_PID class:\n
        pid_controller = Rotational_PID(Drivetrain1, 0.5, 0.4, 0.3, 3.0)\n

        ### Example call to rotate to a setpoint:\n
        pid_controller.Rotate(90.0)\n
        - Rotate takes 1 positional argument: setpoint (float)\n

        ## IMPORTANT: This Rotational PID controller requires an odometry pod to be on the right of the robot
    """
    
    def __init__(self, Drivetrain: "Drivetrain | None" = None, kP: float = 0.0, kI: float = 0.0, kD: float = 0.0, tolerance: float = 0.0):
            
        self.kP = kP
        self.kI = kI    
        self.kD = kD
        self.tolerance = tolerance
        if Drivetrain:
            self.left_motors = Drivetrain.left_motors
            self.right_motors = Drivetrain.right_motors
            self.drivetrain = Drivetrain
            self.imu  = Drivetrain.imu
            self.lvt = Drivetrain.vt # Local Vertical Tracking
            self.lht = Drivetrain.ht # Local Horizontal Tracking
        else:
            raise ValueError("Drivetrain cannot be None")

    def Rotate(self, setpoint: float, tolerance: float):
        global X, Y, H, brain
    
        if self.lvt and self.lht and self.imu:
            self.PMV = self.lvt.position(DEGREES)
            self.PMH = self.lht.position(DEGREES)
            self.PH  = self.imu.heading()
            
        previous_time = time.time()    
        heading_error = setpoint - H
        heading_error = math.atan2(math.sin(heading_error), math.cos(heading_error))
        previous_error = heading_error
        turn_Integral = 0

        while abs(heading_error) > tolerance:

            brain.screen.set_cursor(1, 1)
            brain.screen.clear_screen()
            brain.screen.print("X:", round(X,3), "Y:", round(Y,3), "H:", round(math.degrees(H), 3))
                #---------------------------------- O D O M E T R Y ---------------------------------------#
            

                #----------------------------------  Proportional Integral Derivative  ---------------------------------------#

                
            heading_error = setpoint - H
            heading_error = math.atan2(math.sin(heading_error), math.cos(heading_error))
              # Normalize angle
                
            #sign_dist_error = distance_error * math.cos(heading_error)

            # PID Time Delta
            current_time = time.time()
            dt = current_time - previous_time
            if dt == 0:
                dt = 0.01

            # PID Terms
            turn_Proportional = heading_error
            turn_Integral += turn_Proportional * dt
            turn_Derivative = (turn_Proportional - previous_error) / dt

            # Final Drive and Turn Outputs #CHange to remove drive_direction
            turn_output =  self.kP * turn_Proportional + self.kI * turn_Integral + self.kD * turn_Derivative
            output = max(min(turn_output, 12), -12)
            #  Drive outputs

            # Set motor speeds
            #drivetrain.turn_to_heading(math.degrees(target_angle), DEGREES)
            self.left_motors.spin(FORWARD, output, VOLT)
            self.right_motors.spin(FORWARD, -output, VOLT)

            #  Exit if close enough

            # Update state
            previous_error = heading_error
            previous_time = current_time
                    
            # This is here to ensure that either: a. We stop when we are close enough to a target location, or 
            # b. We stop the robot encase of a timeout where the robot is stuck someplace
                    # input to detect objects

                    # This checks for any obstacles within the robot's way and if there are some then I will have some code run which 
                    # reroutes the robot
                    
                    # A curve function to reroute the robot around the objects and or goals
                    # Standard form of a parabola
                    
            # Add a wait block so as not to run immediately after the fact- we get better, more usable measuremnts of our movemen        
            
            wait(50, MSEC)

class Pure_Pursuit:
        """ ### Pure Pursuit - 
            Pure pursuit, much like PID, is a robotics control system that, \n
            by manipulating the voltage or percentage output to the motors, allows \n
            for a robot to traverse a predetermiend path. \n

            ## Arguements - 
            - Drivetrain : Drivetrain Class
            - lookahead_distance : float, default = 1.0

            ## Returns - 
            - An Instance of the Pure Pursuit class
            - 
        """
        def __init__(self, Drivetrain: "Drivetrain", lookahead_distance: float = 1.0):
            self.drivetrain = Drivetrain
            self.lad = lookahead_distance

        def sgn(self, num):
                if num >= 0:
                    return 1
                elif num <= 0:
                    return -1
                
        def Pursue(self, crp: tuple, pt1: tuple, pt2: tuple, lkahd: float): # Look ahead distance
            """
            
            
            
            """
            global X, Y, H, brain  

            CurX = crp[0]
            CurY = crp[1]

            # Line points 
            x1 = pt1[0]
            y1 = pt1[1]
            x2 = pt2[0]
            y2 = pt2[1]
            
            x1_Offset = x1 - CurX
            y1_Offset = y1 - CurY
            x2_Offset = x2 - CurX
            y2_Offset = y2 - CurY
            
            intersecFound = False

            dx = x2_Offset - x1_Offset
            dy = y2_Offset - y1_Offset
            dr = math.sqrt(dx**2 + dy**2)
            D = x1_Offset * y2_Offset - x2_Offset * y1_Offset
            Discrim = (lkahd**2) * (dr**2) - (D**2)

            if Discrim >= 0:

                sol_x1 = (D * dy + self.sgn(dy) * dx * np.sqrt(Discrim)) / dr**2
                sol_x2 = (D * dy - self.sgn(dy) * dx * np.sqrt(Discrim)) / dr**2
                sol_y1 = (- D * dx + abs(dy) * np.sqrt(Discrim)) / dr**2
                sol_y2 = (- D * dx - abs(dy) * np.sqrt(Discrim)) / dr**2
                
                # add CurX and CurY back to the solutions, offset the system back to its original position
                sol1 = [sol_x1 + CurX, sol_y1 + CurY]
                sol2 = [sol_x2 + CurX, sol_y2 + CurY]
                
                # find min and max x y values
                minX = min(x1, x2)
                maxX = max(x1, x2)
                minY = min(y1, y2)
                maxY = max(y1, y2)
                
                # check to see if any of the two solution points are within the correct range
                # for a solution point to be considered valid, its x value needs to be within minX and maxX AND its y value needs to be between minY and maxY
                # if sol1 OR sol2 are within the range, intersection is found
                if (minX <= sol1[0] <= maxX and minY <= sol1[1] <= maxY) or (minX <= sol2[0] <= maxX and minY <= sol2[1] <= maxY) :
                    intersectFound = True 
                    
                    # now do a more detailed check to determine which point is valid, which is not
                    if (minX <= sol1[0] <= maxX and minY <= sol1[1] <= maxY) :
                        print ('solution 1  is valid!') 
                    if (minX <= sol2[0] <= maxX and minY <= sol2[1] <= maxY) :
                        print ('solution 1 is valid!')


class VEX_Routines:

    """
    ## <SC6> An Autonomous Win Point: 
        This is awarded to any Alliance that ends the Autonomous Period with all
        of the following tasks completed, and that has committed no Violations during the Autonomous Period:
        1. At least seven (7) Blocks of the Alliance’s color are Scored.
        2. At least three (3) different Goals include at least one (1) Scored Block of the Alliance’s color.
        3. At least three (3) Blocks of the Alliance’s color have been removed from Loaders adjacent to the
        Alliance’s Alliance Station.
        4. Neither Robot is contacting the Park Zone barrier

    #### This class hereon will be utilized in creating full paths towards an Autonomous Win Point as well as the Autonomous Bonus
    """
    class Autonomous_Win_Point():

        def __init__(self, drivetrain: "Drivetrain"):

            self.drivetrain = drivetrain


        def get_Autonomous_Win_Point(self):
            pass


    class Autonmous_Bonus():

        def __init__(self, drivetrain) -> None:
            self.drivetrain = drivetrain



        def get_Autonomous_Bonus(self):
            pass