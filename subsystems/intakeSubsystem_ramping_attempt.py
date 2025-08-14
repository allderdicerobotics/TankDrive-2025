from commands2 import Subsystem
import wpilib
import rev
import time

class IntakeSubsystem(Subsystem):

    def __init__(self):
        self.spinningUp = False
        self.interrupt = False
        SPARK_ID = 2
        self.CURRENT_LIMIT_THRESHOLD = 40

        self.intake = rev.SparkMax(SPARK_ID, rev.SparkMax.MotorType.kBrushless)
        self.stop()

        self.intakeConfig = rev.SparkMaxConfig().smartCurrentLimit(self.CURRENT_LIMIT_THRESHOLD).inverted(True)

        self.intake.configure(
            self.intakeConfig,
            rev.SparkBase.ResetMode.kResetSafeParameters,
            rev.SparkBase.PersistMode.kPersistParameters
        )

        

    def runIntake(self):
        if self.spinningUp == False and self.interrupt == False:
            self.spinningUp = True
            timer = time.time()
            currenttime = time.time()
            while True:
                currenttime = time.time()
                if currenttime < timer + 0.1:
                    self.intake.set(.2)
                elif currenttime < timer + 0.21:   
                    self.intake.set(.4)
                elif currenttime < timer + 0.34:   
                    self.intake.set(.6)
                elif currenttime < timer + 0.5:   
                    self.intake.set(.8)
                if self.interrupt == True or currenttime >= timer + 0.5:
                    break
            if self.interrupt == False:
                self.intake.set(1)
            print("done spinning up")
            self.spinningUp = False

    def runOuttake(self):
        self.interrupt = True
        while self.spinningUp == True:
            pass
        self.intake.set(-1)
        self.interrupt = False

    def outTakeAuto(self):
        self.intake.set(.18)
        
    def stop(self):
        self.interrupt = True
        while self.spinningUp == True:
            pass
        self.intake.set(0)
        self.interrupt = False

    def runIntakeSlow(self):
        self.intake.set(-.1)
    
    # def raiseCurrentLimit(self):
    #     if (self.CURRENT_LIMIT_THRESHOLD is not 70):
    #         self.CURRENT_LIMIT_THRESHOLD = 70
    #         self.intakeConfig.smartCurrentLimit(self.CURRENT_LIMIT_THRESHOLD)

    # def lowerCurrentLimit(self):
    #     if (self.CURRENT_LIMIT_THRESHOLD is not 27):
    #         self.CURRENT_LIMIT_THRESHOLD = 27
    #         self.intakeConfig.smartCurrentLimit(self.CURRENT_LIMIT_THRESHOLD)