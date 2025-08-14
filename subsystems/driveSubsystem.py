from commands2 import Subsystem
import rev
import wpilib
from wpimath.filter import SlewRateLimiter
import wpimath
import wpimath.geometry
import wpimath.kinematics
from subsystems.distanceSensor import DistanceSensor
import time

class DriveSubsystem(Subsystem):
    


    def __init__(self):
        self.speedFilter = SlewRateLimiter(3.0)
        self.rotationFilter = SlewRateLimiter(7.0)
        self.pid_controller = wpimath.controller.PIDController(0.0004, 0.0001, 0.0)
        self.last_output = 0

        self.leftDriveFront = rev.SparkMax(4, rev.SparkMax.MotorType.kBrushless)
        self.leftDriveFront.configure(
            rev.SparkMaxConfig(),
            rev.SparkBase.ResetMode.kResetSafeParameters,
            rev.SparkBase.PersistMode.kPersistParameters
        )
        self.leftDriveRear = rev.SparkMax(21, rev.SparkMax.MotorType.kBrushless)
        self.leftDriveRear.configure(
            rev.SparkMaxConfig(),
            rev.SparkBase.ResetMode.kResetSafeParameters,
            rev.SparkBase.PersistMode.kPersistParameters
        )
        self.left = wpilib.MotorControllerGroup(self.leftDriveFront, self.leftDriveRear)

        self.rightDriveFront = rev.SparkMax(17, rev.SparkMax.MotorType.kBrushless)
        self.rightDriveFront.configure(
            rev.SparkMaxConfig(),
            rev.SparkBase.ResetMode.kResetSafeParameters,
            rev.SparkBase.PersistMode.kPersistParameters
        )
        self.rightDriveRear = rev.SparkMax(6, rev.SparkMax.MotorType.kBrushless)
        self.rightDriveRear.configure(
            rev.SparkMaxConfig(),
            rev.SparkBase.ResetMode.kResetSafeParameters,
            rev.SparkBase.PersistMode.kPersistParameters
        )

        self.right = wpilib.MotorControllerGroup(self.rightDriveFront, self.rightDriveRear)

        self.robotDrive = wpilib.drive.DifferentialDrive(
            self.left, 
            self.right
        )

        self.robotDrive.setSafetyEnabled(False)
        self.autoDistance = 0
        
        # We need to invert one side of the drivetrain so that positive voltages
        # result in both sides moving forward. Depending on how your robot's
        # gearbox is constructed, you might have to invert the left side instead.
        self.right.setInverted(True)
        self.slewLimit = 0.05
        self.leftDriveFront.getEncoder().setPosition(0)
        self.leftEncoder = self.leftDriveFront.getEncoder()
        self.rightEncoder = self.rightDriveFront.getEncoder()
        self.leftEncoder.setPosition(0)
        self.rightEncoder.setPosition(0)
        self.leftEncoderPast = 0
        self.rightEncoderPast = 0
        self.pose = wpimath.geometry.Pose2d(0,0,0)
        self.kinematics = wpimath.kinematics.DifferentialDriveKinematics(0.551)
        
        self.wpilibVelocityPerRobotVelocity = 1
        self.metersPerMotorRotation = (1 / 8.46) * (6 * 3.14159265) * (0.0254) # (wheel rot / motor rot) * (inch / wheel rot) * (meter / inch)

        self.distanceSensor = DistanceSensor()

    def scaleSpeed(self, speed, rotation, scalespeed, scalerotation):
        '''Takes speed, rotation, scalespeed, scalerotation\n
        Outputs a new speed, rotation scaled and filtered'''

        leftVelocity = -self.leftEncoder.getVelocity()
        rightVelocity = self.rightEncoder.getVelocity()

        sfiltered = self.speedFilter.calculate(pow(speed,3))
        # if abs(speed) < .05 and abs(leftVelocity) < 300 and abs(rightVelocity) < 300:
        if abs(speed) < .05 and abs(sfiltered) < .05:
            s = 0
        else:
            s = self.sign(sfiltered)*0.14 + sfiltered * .86 * scalespeed
    
        
        rfiltered = self.rotationFilter.calculate(-pow(rotation, 7) * .9)
        # print(r)
        # if abs(rotation) < .05 and abs(leftVelocity) < 300 and abs(rightVelocity) < 300:
        if abs(rotation) < .05 and abs(rfiltered) < .05:
            r = 0
        else:
            r = self.sign(rfiltered)*0.22 + rfiltered * .78 * scalerotation
        return s,r
        
    def getEncoders(self):
        '''Returns drive motor encoder positions in meters driven as tuple(left,right)\n
        based on the front motor with positive being forward'''
        return (self.leftEncoder.getPosition() * self.metersPerMotorRotation,-self.rightEncoder.getPosition() * self.metersPerMotorRotation)
    
    def updatePose(self):
        '''Updates robot pose based on how encoder values have changed\n
        Call as often as possible'''
        left, right = self.getEncoders()
        dleft, dright = left - self.leftEncoderPast, right - self.rightEncoderPast
        self.pose = self.pose.exp(self.kinematics.toTwist2d(dleft,dright))
        self.leftEncoderPast, self.rightEncoderPast = left, right

    def getPose(self):
        '''Returns current robot pose as wpimath.geometry.Pose2d'''
        self.updatePose()
        return self.pose
    
    def resetPose(self, pose):
        '''Sets robot pose to given pose'''
        self.pose = pose

    def getRobotRelativeSpeeds(self):
        '''returns current chassis speeds in m/s and rad/s as wpimath.kinematics._kinematics.ChassisSpeeds\n
        +x = forward, y = strafe, +theta = counterclockwise rotation'''
        return self.kinematics.toChassisSpeeds(wpimath.kinematics.DifferentialDriveWheelSpeeds(self.leftEncoder.getVelocity() * self.metersPerMotorRotation / 60,-self.rightEncoder.getVelocity() * self.metersPerMotorRotation / 60))
    
    def arcadeDrive(self, speed, rotation):
        # Use DifferentialDrive to control the robot
        s, r = self.scaleSpeed(speed, rotation, .8, .4)
        #s, r = self.scaleSpeed(speed, rotation, .65, .35)
        self.robotDrive.arcadeDrive(s, r)

    def extendedArcadeDrive1(self, speed, rotation):
        # Use DifferentialDrive to control the robot
        s, r = self.scaleSpeed(speed, rotation, .4, 1/3)
        self.robotDrive.arcadeDrive(s, r)

    def extendedArcadeDrive2(self, speed, rotation):
        # Use DifferentialDrive to control the robot
        s, r = self.scaleSpeed(speed, rotation, 1/3.25, 1/5)
        self.robotDrive.arcadeDrive(s, r)
    
    def extendedArcadeDrive3(self, speed, rotation):
        # Use DifferentialDrive to control the robot
        s, r = self.scaleSpeed(speed, rotation, 1/3.75, 1/5)
        self.robotDrive.arcadeDrive(s, r)

    def arcadeDriveNoSlew(self, speed, rotation):
        # Use DifferentialDrive to control the robot
        self.robotDrive.arcadeDrive(speed, rotation)

    def stop(self):
        self.robotDrive.arcadeDrive(0, 0)

    def setAutoGoal(self, distance):
        self.autoDistance = distance

    def autoStart(self,settime):
        self.robotDrive.arcadeDrive(-.3, 0)
        time.sleep(settime)

    def autoDrive(self):
        currentPosition = self.distanceSensor.get_proximity()
        self.pid_controller.setSetpoint(self.autoDistance)
        pid_output = self.pid_controller.calculate(currentPosition)

        delta = pid_output - self.last_output
        if delta > self.slewLimit:
            pid_output = self.last_output + self.slewLimit

        self.robotDrive.arcadeDrive(.75 * pid_output, 0)
        self.last_output = pid_output

    def sign(self, number):
        if number >= 0:
            return 1
        else:
            return -1
        
    # def arcadeDrive(self, speed, rotation):
    #     # Use DifferentialDrive to control the robot
    #     #self.robotDrive.arcadeDrive(speed * .8, rotation * -.4)
    #     self.robotDrive.arcadeDrive(pow(speed, 3) * .65, rotation * -.4)

    # def extendedArcadeDrive1(self, speed, rotation):
    #     # Use DifferentialDrive to control the robot
    #     # s, r = self.scaleSpeed(speed, rotation, .4, 1/3)
    #     # self.robotDrive.arcadeDrive(s, r)
    #     self.robotDrive.arcadeDrive(pow(speed, 3) * .4, rotation * -1/3)

    # def extendedArcadeDrive2(self, speed, rotation):
    #     # Use DifferentialDrive to control the robot
    #     # s, r = self.scaleSpeed(speed, rotation, 1/3.25, 1/3)
    #     # self.robotDrive.arcadeDrive(s, r)
    #     self.robotDrive.arcadeDrive(pow(speed, 3) * 1/3.25, rotation * -1/3)
    
    # def extendedArcadeDrive3(self, speed, rotation):
    #     # Use DifferentialDrive to control the robot
    #     # s, r = self.scaleSpeed(speed, rotation, 1/3.75, 1/3)
    #     # self.robotDrive.arcadeDrive(s, r)
    #     self.robotDrive.arcadeDrive(pow(speed, 3) * 1/3.75, rotation * -1/3)

    # def arcadeDriveNoSlew(self, speed, rotation):
    #     # Use DifferentialDrive to control the robot
    #     # self.robotDrive.arcadeDrive(speed, rotation)
    #     self.robotDrive.arcadeDrive(speed * .4, rotation * -1/3)

    # def stop(self):
    #     self.robotDrive.arcadeDrive(0, 0)

    # def setAutoGoal(self, distance):
    #     self.autoDistance = distance

    # def autoStart(self):
    #     self.robotDrive.arcadeDrive(-.3, 0)
    #     time.sleep(2)

    # def autoDrive(self):
    #     currentPosition = self.distanceSensor.get_proximity()
    #     self.pid_controller.setSetpoint(self.autoDistance)
    #     pid_output = self.pid_controller.calculate(currentPosition)