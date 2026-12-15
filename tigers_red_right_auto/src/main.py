# ------------------------------------------
# 
# 	Project: Victors Tigers Auto 5.0.0
#	Author: Victor Dvorson
# 
# ------------------------------------------

"""
TO DO:
--------------------------------

--------------------------------
"""

# Library imports
import time
from vex import *
import math as m

# Brain should be defined by default
brain=Brain()

# Robot configuration code
motorFL = Motor(Ports.PORT10, GearSetting.RATIO_6_1, True)   # front-left
motorFR = Motor(Ports.PORT1, GearSetting.RATIO_6_1, False)  # front-right
motorBL = Motor(Ports.PORT9, GearSetting.RATIO_6_1, True)   # back-left
motorBR = Motor(Ports.PORT3,  GearSetting.RATIO_6_1, False)  # back-right
motorML = Motor(Ports.PORT8, GearSetting.RATIO_6_1, True)   # mid-left
motorMR = Motor(Ports.PORT2,  GearSetting.RATIO_6_1, False)  # mid-right

elevationL = Motor(Ports.PORT4, GearSetting.RATIO_6_1, False)
elevationR = Motor(Ports.PORT6, GearSetting.RATIO_6_1, True)

digital_out_a = DigitalOut(brain.three_wire_port.a)
trackingWheelBack = Rotation(Ports.PORT15, True)
trackingWheelVertL= Rotation(Ports.PORT11, True)
inertial_1 = Inertial(Ports.PORT7)

limit_switch_h = Limit(brain.three_wire_port.h)


controller_1 = Controller(PRIMARY)

#x and y position of the robot in inches
x = 0
y = 0

#velocity of robot in inches per second.
velocityForward = 0


stopCondition = False
distanceLeft = 0


# wait for rotation sensor to fully initialize
wait(30, MSEC)

def play_vexcode_sound(sound_name):
    # Helper to make playing sounds from the V5 in VEXcode easier and
    # keeps the code cleaner by making it clear what is happening.
    print("VEXPlaySound:" + sound_name)
    wait(5, MSEC)

# add a small delay to make sure we don't print in the middle of the REPL header
wait(200, MSEC)
# clear the console to make sure we don't have the REPL in the console
print("\033[2J")

#endregion VEXcode Generated Robot Configuration

# Library imports
from vex import *

drivetrainWidth = 0

# Begin project code
"""
Function that sets the speed of the drivetrain motors.
leftSpeed: Number that gets set to the left speed of the drivetrain
    Floating Point
rightSpeed: Number that gets set to the right speed of the drivetrain
    Floating Point

Returns: Nothing
"""
def drivetrain(leftSpeed, rightSpeed):
    motorFL.spin(FORWARD, leftSpeed, PERCENT)
    motorML.spin(FORWARD, leftSpeed, PERCENT)
    motorBL.spin(FORWARD, leftSpeed, PERCENT)
    motorFR.spin(FORWARD, rightSpeed, PERCENT)
    motorMR.spin(FORWARD, rightSpeed, PERCENT)
    motorBR.spin(FORWARD, rightSpeed, PERCENT)


def position(startingX, startingY, trackingwheelDiamiter, BackTrackingWheelOffset = 0):

    """
    This is a threaded function
    Position function that tracks the position of the robot in inches and the velocity of the robot in inches per second.
    Uses the average of  5 measurments for velocity.

    Inputs:
      startingX: the starting position of the robot in inches
      startingY: the starting position of the robot in inches
      trackingwheelDiamiter: the diameter of the tracking wheels in inches
      BackTrackingWheelOffset: the offset of the back tracking wheel from the turning center of the robot in inches (Can be calucated with mode 3). Default = 0

    """

    global x
    global y
    global velocityForward

    x = startingX
    y = startingY

    previousTrackingAngleL = 0
    previousTrackingAngleB = 0

    previousAngle = inertial_1.heading(DEGREES)

    trackingWheelVertL.set_position(0, DEGREES)
    trackingWheelBack.set_position(0, DEGREES)

    #The time between velocity measurments, must wait for tracking wheel to update.
    lastVelocityGetTime = brain.timer.time(MSEC) - 20
    velocityForwardArr = [0,0,0,0]

    while True:
        lastLoopTime = brain.timer.time(MSEC)

        angle = inertial_1.heading(DEGREES)
        #This is so that you can move the center of the position with back wheel offset.
        #When the robot rotates, the back tracking wheel also rotates even if you want your center to be the center of rotation.
        deltaAngle = moveAngleWithinRange(0, angle - previousAngle)
        #Negative value for tracking wheel offset means the tracking wheel is behind the turning center.
        rotationDistanceOffset = -m.radians(deltaAngle)*BackTrackingWheelOffset

        currentTrackingAngleL = trackingWheelVertL.position(DEGREES)
        deltaTrackingAngleL = currentTrackingAngleL-previousTrackingAngleL

        currentTrackingAngleB = trackingWheelBack.position(DEGREES)
        deltaTrackingAngleB = currentTrackingAngleB-previousTrackingAngleB

        previousTrackingAngleL = currentTrackingAngleL
        previousTrackingAngleB = currentTrackingAngleB
        previousAngle = angle

        trackDistL = -deltaTrackingAngleL/360*trackingwheelDiamiter*m.pi
        trackDistB = -deltaTrackingAngleB/360*trackingwheelDiamiter*m.pi

        x += m.sin(m.radians(angle))*trackDistL + m.cos(m.radians(angle))*(trackDistB+rotationDistanceOffset)
        y += m.cos(m.radians(angle))*trackDistL - m.sin(m.radians(angle))*(trackDistB+rotationDistanceOffset)


        if (mode == 1):
            print("x: ", round(x,2), "y: ", round(y,2), "angle: ", round(angle,2))

        #Velocity averaged over >60 msec
        #Array of speeds with 3 elements, later averaged to make forwardSpeed.
        for i in range(len(velocityForwardArr)-1,0,-1):
            velocityForwardArr[i] = velocityForwardArr[i-1]
        velocityForwardArr[0] = trackDistL/((brain.timer.time(MSEC)-lastVelocityGetTime)/1000)
        lastVelocityGetTime = brain.timer.time(MSEC)

        #take the average of the array
        velocityForward = sum(velocityForwardArr)/(len(velocityForwardArr))

        if (brain.timer.time(MSEC)-lastLoopTime < 20):
            wait(20 - brain.timer.time(MSEC)+lastLoopTime, MSEC)


        if (limit_switch_h.pressing() and elevationL.position() != 0):
            elevationL.set_position(0, DEGREES)
            elevationR.set_position(0, DEGREES)
            
        



"""
Function to take x, y, and a direction, True being forward and False being reverse.
x: x position inputed into the moveTo function
    floating point number
y: y position inputed into the moveTo function
    floating point number
directionBool: a boolean version of direction, only taking two inputs, True (forward) and False (reverse)

Returns a floating point angle in degrees
"""
def calculateTargetAngle(targX, targY, directionBool):
    global x
    global y

    #Vector from where the robot actually is to the target
    deltaX = targX - x
    deltaY = targY - y

    #If direction is not forward, take a point in the exact oppisite direction by negating the vector.
    #This must happen AFTER subtracting the robot position -- negating targX/targY first only gives
    #the same answer when the robot sits at the origin.
    if directionBool == False:
        deltaX *= -1
        deltaY *= -1

    #Uses atan2 to find the angle
    #Note: atan2 uses inputs, (y,x) but since our initial direction (angle = 0) is the y axis, we must use (x,y)
    targetAngle = m.atan2(deltaX,deltaY)
    #Converts to degrees
    targetAngle = 360*targetAngle/(m.pi*2)
    return targetAngle


def moveAngleWithinRange(referanceAngle, secondAngle):
    """
    A function to move an angle (secondAngle) to within +-180 degrees of the reference angle (referanceAngle)
    This is to ensure that the robot will always take the sortest path to an angle, which can always be achived with <= 180 degree turn
    referanceAngle: float
    secondAngle: float

    returns a floating point angle in degrees
    """

    return secondAngle-360*round((secondAngle-referanceAngle)/360)




def getMTD(targetAngle, endAngle, robotAngle):
    """
    Gets the MTD which is a modified target angle that accounts for the ending angle inputted into this function.

    Then it moves it to within 180 degrees of the robotAngle to ensure distance traveled is minimum.

    targetAngle: Floating point angle in degrees
    robotAngle: Floating point angle in degrees

    returns a floating point angle in degrees
    """

    #calculates MTD
    MTD = 2*targetAngle-endAngle

    #Moves MTD
    MTD =moveAngleWithinRange(robotAngle,MTD)

    return MTD



def convertToArcDistance(linearDistance, MTD, endAngle):
    """
    Converts the straight line distance to the target into the distance the robot 
    will take if it travels in an arc.
    Returns float of distance in inches.
    """

    arcAngle = moveAngleWithinRange(0, MTD-endAngle)

    #Straight shot. Also guards the 0/0 in the formula below (whose limit is exactly linearDistance).
    if abs(arcAngle) < 1e-6:
        return linearDistance

    #Wrapping caps |arcAngle| at 180, so sin(arcAngle/2) can no longer be zero here.
    return linearDistance*m.radians(arcAngle)/(2*m.sin(m.radians(arcAngle/2)))



def getArcModifiers(arcDistance, MTD, endAngle, width, arcLockRadius = 1):
    """
    Speed scale for each side so each side covers the distance its own wheel travels on the arc.

    arcDistance: signed arc length to the target in inches, negative for reverse
    MTD: modified target direction in degrees
    endAngle: heading the robot should finish at in degrees
    width: drivetrain track width in inches, wheel to wheel

    returns (leftScale, rightScale)
    """

    if arcDistance < arcLockRadius:
        return (1,1)
    #makes math a little simpler
    arcAngle = moveAngleWithinRange(0, MTD-endAngle)
    
    #arcDistance is already negative for reverse, which swaps which side travels further.
    halfTrack = width*m.radians(arcAngle)/(2*arcDistance)
    leftScale = 1-halfTrack
    rightScale = 1+halfTrack

    #Makes sure maximum modifier is 1 This is important because we want the straight line speed of the robot to be faster than when it is turning.
    biggest = max(abs(leftScale), abs(rightScale))
    if biggest > 1:
        leftScale /= biggest
        rightScale /= biggest
    
    return (leftScale, rightScale)



a = 0#quadratic
b = 99.2 #linear
c = 0.8 #verticalTranslation
d = 0.4 #deadzone
p = 1#power

def linearize(leftMS, rightMS):
    """
    A function to linearize the motor speeds so an input of 50% will actually be 50% of the max speed, not 50% of the max voltage which is what the motors actually take in.
    leftMS: the left , unlinearized, motor speed as a percentage from -100 to 100
    rightMS: the right, unlinearized, motor speed as a percentage from -100 to 100
    Returns a two digit tuple of the left and right motor speeds, linearized, as percentages from -100 to 100
    """

    global a,b,c,d,p   
    leftMS = inputCurve(leftMS, a,b,c,d,p)
    rightMS = inputCurve(rightMS, a,b,c,d,p)

    return (leftMS, rightMS)


#Uses inputCurveRaw but takes into account a deadzone.
def inputCurve(input, a, b, c, d, p):
    input /= 100

    if(input >= d/100):
        #Modified input
        y = inputCurveRaw((1+d/100)*(input-d/100), a,b,p) + c/100

    elif (input <= -d/100):
        input *= -1
        y = -inputCurveRaw((1+d/100)*(input-d/100), a,b,p) - c/100

    else:
        y = 0

    return y*100

#Linearization function that doesnt account for deadzone
def inputCurveRaw(input, a, b, p):
    y = (a/100)*pow(input,p) +  (b/100)*input
    return y

def moveToDW(targX, targY, endAngle, direction, pointOfIntrestOffset, turnSpeedMult = 1.0, moveSpeedMult = 1.0, dontTurn = False):
    threadMoveTo = Thread(moveTo, (targX, targY, endAngle, direction, pointOfIntrestOffset, turnSpeedMult, moveSpeedMult, dontTurn))


def moveTo(targX, targY, endAngle, direction, pointOfIntrestOffset = 0, turnSpeedMult = 1.0, moveSpeedMult = 1.0, dontTurn = False):
    global x
    global y
    global stopCondition
    global distanceLeft
    global velocityForward
    global drivetrainWidth

    stopCondition = False

    if direction == "reverse":
        directionBool = False
    elif direction == "forward":
        directionBool = True
    else:
        print("Invalid direction")
        stopCondition = True
        wait(200, MSEC)
        stopCondition = False
        return

    #Instead of trying to account for the POIO, just move the end point where it needs to be
    #Pos values for POIO move mean the POI is in front of turning center, so the target needs to be move backward.
    if pointOfIntrestOffset != 0:
        targX -= pointOfIntrestOffset*m.sin(m.radians(endAngle))
        targY -= pointOfIntrestOffset*m.cos(m.radians(endAngle))

    
    #P and D components for PID loop tunring
    pTurningComponent = 0.5*turnSpeedMult

    dTurningComponent = 0.05 #Dont know why this is so low but it works

    #P and D components for DRIVING loop tunring
    pDriveTurningComponent = 0.5

    dDriveTurningComponent = 0

    #How close to MTD (in degrees) counts as done. Recomended to stay wider than inverse of p component.
    turnExitWindow = 1.5

    #P and D components for PID loop moving forward
    pMoveComponent = 2.5*moveSpeedMult
    dMoveComponent = 0.1*moveSpeedMult

    #Must stay wider than deadzone/pMoveComponent
    moveExitWindow = 0.3
    moveSettleCount = 3

    #Inside this radius (inches) stop re-aiming at the point and just hold endAngle (ONLY APLIES TO TURNING FUNCTION, DOES NOT APPLY TO ARC LOCKING).
    headingLockRadius = 1

    arcLockingRadius = 2

    #timeout
    moveTimeout = 5000 #msec

    #Period of both loops and time between telemetry points.
    loopPeriod = 10 #msec

    telemetryCount = 0

    #turning loop

    timeStart = brain.timer.time(MSEC)
    if dontTurn == False:
        while True:

            #Defines the angle as a heading in degrees
            robotAngle = inertial_1.heading(DEGREES)
            #Defines the angle change rate as a rate in degrees per second
            robotAngleChangeRate = inertial_1.gyro_rate(AxisType.ZAXIS, VelocityUnits.DPS)

            #Raw straight line target angle to point
            targetAngle = calculateTargetAngle(targX,targY,directionBool)

            #Gets modifed target angle, explaied in detail above the method.
            MTD = getMTD(targetAngle, endAngle, robotAngle)

            leftSpeedRaw = pTurningComponent*(MTD-robotAngle) #Proportional component
            leftSpeedRaw -= pTurningComponent*dTurningComponent*robotAngleChangeRate  #Derivative component

            """
            if MTD-robotAngle > 0:
                if leftSpeedRaw < 1:
                    leftSpeedRaw = 1
            else:
                if leftSpeedRaw > -1:
                    leftSpeedRaw = -1
            """
        

            rightSpeedRaw = -leftSpeedRaw

            linearizedSpeeds = linearize(leftSpeedRaw, rightSpeedRaw)
            drivetrain(linearizedSpeeds[0], linearizedSpeeds[1])
            if telemetryCount % 10 == 0:
                print("speed ", round(linearizedSpeeds[0],1), "left to turn:", round(MTD-robotAngle,1), "p component:", round(pTurningComponent*(MTD-robotAngle),1), "d component:", round(-pTurningComponent*dTurningComponent*robotAngleChangeRate,1))

            if robotAngle <= MTD+turnExitWindow and robotAngle >= MTD-turnExitWindow:
                print("Done Turning Time elapsed: ", brain.timer.time(MSEC)-timeStart)
                break

            wait(loopPeriod, MSEC)
                
            telemetryCount += 1
    drivetrain(0,0)

    
    #Second PID loop to drive the robot along the arc onto the point, holding the heading with the
    #same turning PD so the path stays curved.
    #Condition checked at the end

    wait(100, MSEC) #Short settle so the gyro rate reads zero before anything starts steering off it.
    settleCounter = 0
    previousArcDistance = None
    moveStartTime = brain.timer.time(MSEC)

    lastMoveSpeed = 0
    while stopCondition == False:

        #Defines the angle as a heading in degrees
        robotAngle = inertial_1.heading(DEGREES)
        #Defines the angle change rate as a rate in degrees per second
        robotAngleChangeRate = inertial_1.gyro_rate(AxisType.ZAXIS, VelocityUnits.DPS)

        #Straight line distance left to cover
        linearDistance = m.sqrt(pow(targX-x,2)+pow(targY-y,2))

        #Raw straight line target angle to point
        targetAngle = calculateTargetAngle(targX,targY,directionBool)

        if linearDistance > headingLockRadius:
            #Gets modifed target angle, explaied in detail above the method.
            MTD = getMTD(targetAngle, endAngle, robotAngle)
            #Converts linear distance to arc
            arcDistance = convertToArcDistance(linearDistance, MTD, endAngle)
        else:
            MTD = moveAngleWithinRange(robotAngle, endAngle)
            #if within a small radius of target uses linear distance intead of arc.
            arcDistance = linearDistance

        distanceLeft = arcDistance
       
        
        if directionBool == False:
            arcDistance = -arcDistance
            linearDistance = -linearDistance

        #Straight moves return (1,1).  important: fix this bug later! ??
        arcScales = getArcModifiers(arcDistance, robotAngle, endAngle, drivetrainWidth, arcLockingRadius)
        leftScale = arcScales[0]
        rightScale = arcScales[1]

        turnSpeed = pDriveTurningComponent*(MTD-robotAngle) #Proportional component turning
        turnSpeed -= pDriveTurningComponent*dDriveTurningComponent*robotAngleChangeRate  #Derivative component turning

        moveSpeed = pMoveComponent*linearDistance #Proportional component moving

        moveSpeed -= dMoveComponent*velocityForward  #Derivative component moving
        """
        if previousArcDistance != None:
            #arc distance is just the dintance to target but accounting for the curved path.
            moveSpeed += pMoveComponent*dMoveComponent*(arcDistance-previousArcDistance)/(loopPeriod/1000)  #Derivative component moving
        previousArcDistance = arcDistance
        """

        turnSpeed = max(-100, min(100, turnSpeed))
        #moveHeadroom = 100-abs(turnSpeed) Maybe unneeded?
        #moveSpeed = max(-moveHeadroom, min(moveHeadroom, moveSpeed))

        if moveSpeed > lastMoveSpeed+2:
            moveSpeed = lastMoveSpeed+2
        lastMoveSpeed = moveSpeed

        #The scales carry the arc, so turnSpeed only corrects the leftover heading error.
        leftSpeedRaw = moveSpeed*leftScale+turnSpeed
        rightSpeedRaw = moveSpeed*rightScale-turnSpeed

        linearizedSpeeds = linearize(leftSpeedRaw, rightSpeedRaw)
        drivetrain(linearizedSpeeds[0], linearizedSpeeds[1])
        if telemetryCount % 10 == 0:
            print("MTD: ", round(MTD,1), " reading: ", round(robotAngle,1), " dist: ", round(linearDistance,2), " scales: ", round(leftScale,3), round(rightScale,3), " speeds: ", round(linearizedSpeeds[0],1), round(linearizedSpeeds[1],1))

        #Checks to make sure robot is within the exit windows
        if abs(linearDistance) <= moveExitWindow and robotAngle <= MTD+turnExitWindow and robotAngle >= MTD-turnExitWindow:
            settleCounter += 1
        else:
            settleCounter = 0

        #small settle
        if settleCounter >= moveSettleCount:
            print("Done Moving")
            break

        #DOESNT WORK FOR REVERS
        if linearDistance <= headingLockRadius and abs(targetAngle -endAngle) > 135:
            print("OVERSHOOT")
            print(str(x) + ", " + str(y) + ", d:" + str(linearDistance))
            break

        if brain.timer.time(MSEC)-moveStartTime > moveTimeout:
            print("Move timed out")
            break

        wait(loopPeriod, MSEC)
        telemetryCount += 1
        
    drivetrain(0,0)
    stopCondition = True
    wait(200, MSEC)
    stopCondition = False





def moveToLinDW(targX, targY, direction, pointOfIntrestOffset, turnSpeedMult, moveSpeedMult = 1.0, dontTurn = False):
    threadMoveTo = Thread(moveToLin, (targX, targY, direction, pointOfIntrestOffset, turnSpeedMult, moveSpeedMult, dontTurn))


def moveToLin(targX, targY, direction, pointOfIntrestOffset = 0, turnSpeedMult = 1.0, moveSpeedMult = 1.0, dontTurn = False):
    global x
    global y

    if direction == "reverse":
        directionBool = False
    else:
        directionBool = True

    targetAngle = calculateTargetAngle(targX,targY,directionBool)

    moveTo(targX,targY, targetAngle, direction, pointOfIntrestOffset, turnSpeedMult, moveSpeedMult, dontTurn)




"""
This big block of code is commented out because i am changing the implementation of moveToLin to simply call moveTo with just the angle to the target
This is nessasary becuase it simplifies the code for the claw offset.

def moveToLin(targX, targY, direction, moveSpeedMult = 1.0, dontTurn = False):
    global x
    global y
    global stopCondition
    global distanceLeft
    global velocityForward

    stopCondition = False

    if direction == "reverse":
        directionBool = False
    elif direction == "forward":
        directionBool = True
    else:
        print("Invalid direction")
        stopCondition = True
        wait(200, MSEC)
        stopCondition = False
        return

    
    #P and D components for PID loop tunring
    pTurningComponent = 0.7

    dTurningComponent = 0.1 #Dont know why this is so low but it works

    #P and D components for DRIVING loop tunring
    pDriveTurningComponent = 0.75

    dDriveTurningComponent = 0.14

    #How close to MTD (in degrees) counts as done. Recomended to stay wider than inverse of p component.
    turnExitWindow = 1

    #P and D components for PID loop moving forward
    pMoveComponent = 3.5*moveSpeedMult
    dMoveComponent = 0.08*moveSpeedMult

    #Must stay wider than deadzone/pMoveComponent
    moveExitWindow = 0.3
    moveSettleCount = 3

    #Inside this radius (inches) stop re-aiming at the point and just holds current angle.
    headingLockRadius = 0.5

    #timeout
    moveTimeout = 5000 #msec

    #Period of both loops and time between telemetry points.
    loopPeriod = 10 #msec

    telemetryCount = 0

    #turning loop

    timeStart = brain.timer.time(MSEC)
    if dontTurn == False:
        while True:

            #Defines the angle as a heading in degrees
            robotAngle = inertial_1.heading(DEGREES)
            #Defines the angle change rate as a rate in degrees per second
            robotAngleChangeRate = inertial_1.gyro_rate(AxisType.ZAXIS, VelocityUnits.DPS)

            #Raw straight line target angle to point
            targetAngle = calculateTargetAngle(targX,targY,directionBool)

            targetAngle = moveAngleWithinRange(robotAngle,targetAngle)

            #Speeds in percentages
            leftSpeedRaw = pTurningComponent*(targetAngle-robotAngle) #Proportional component
            leftSpeedRaw -= pTurningComponent*dTurningComponent*robotAngleChangeRate  #Derivative component

            #Makes sure speed is at least 1%
            if targetAngle-robotAngle > 0:
                if leftSpeedRaw < 1:
                    leftSpeedRaw = 1
            else:
                if leftSpeedRaw > -1:
                    leftSpeedRaw = -1

            rightSpeedRaw = -leftSpeedRaw

            linearizedSpeeds = linearize(leftSpeedRaw, rightSpeedRaw)
            drivetrain(linearizedSpeeds[0], linearizedSpeeds[1])
            if telemetryCount % 10 == 0:
                print("speed ", round(linearizedSpeeds[0],1), "left to turn:", round(targetAngle-robotAngle,1), "p component:", round(pTurningComponent*(targetAngle-robotAngle),1), "d component:", round(-pTurningComponent*dTurningComponent*robotAngleChangeRate,1))

            if robotAngle <= targetAngle+turnExitWindow and robotAngle >= targetAngle-turnExitWindow:
                print("Done Turning Time elapsed: ", brain.timer.time(MSEC)-timeStart)
                break

            wait(loopPeriod, MSEC)
                
            telemetryCount += 1
    drivetrain(0,0)

    
    #Second PID loop to drive the robot along the arc onto the point, holding the heading with the
    #same turning PD so the path stays curved.
    #Condition checked at the end

    wait(100, MSEC) #Short settle so the gyro rate reads zero before anything starts steering off it.
    settleCounter = 0
    moveStartTime = brain.timer.time(MSEC)

    lastMoveSpeed = 0
    while stopCondition == False:

        #Defines the angle as a heading in degrees
        robotAngle = inertial_1.heading(DEGREES)
        #Defines the angle change rate as a rate in degrees per second
        robotAngleChangeRate = inertial_1.gyro_rate(AxisType.ZAXIS, VelocityUnits.DPS)

        #Straight line distance left to cover
        linearDistance = m.sqrt(pow(targX-x,2)+pow(targY-y,2))

        #Raw straight line target angle to point
        targetAngle = calculateTargetAngle(targX,targY,directionBool)

        if linearDistance > headingLockRadius:
            
           targetAngle = moveAngleWithinRange(robotAngle,targetAngle)
           previousTargetAngle = targetAngle

        else:
            targetAngle = moveAngleWithinRange(robotAngle, previousTargetAngle)
        
        if directionBool == False:
            linearDistance = -linearDistance

        distanceLeft = linearDistance

        #Straight moves return (1,1).  important: fix this bug later! ??

        turnSpeed = pDriveTurningComponent*(targetAngle-robotAngle) #Proportional component turning
        turnSpeed -= pDriveTurningComponent*dDriveTurningComponent*robotAngleChangeRate  #Derivative component turning

        moveSpeed = pMoveComponent*linearDistance #Proportional component moving

        moveSpeed -= dMoveComponent*velocityForward  #Derivative component moving
        ""
        if previousArcDistance != None:
            #arc distance is just the dintance to target but accounting for the curved path.
            moveSpeed += pMoveComponent*dMoveComponent*(arcDistance-previousArcDistance)/(loopPeriod/1000)  #Derivative component moving
        previousArcDistance = arcDistance
        ""

        turnSpeed = max(-100, min(100, turnSpeed))
        #moveHeadroom = 100-abs(turnSpeed) Maybe unneeded?
        #moveSpeed = max(-moveHeadroom, min(moveHeadroom, moveSpeed))

        if moveSpeed > lastMoveSpeed+2:
            moveSpeed = lastMoveSpeed+2
        lastMoveSpeed = moveSpeed

        leftSpeedRaw = moveSpeed+turnSpeed
        rightSpeedRaw = moveSpeed-turnSpeed

        linearizedSpeeds = linearize(leftSpeedRaw, rightSpeedRaw)

        drivetrain(linearizedSpeeds[0], linearizedSpeeds[1])

        if telemetryCount % 10 == 0:
            print("MTD: ", round(targetAngle,1), " reading: ", round(robotAngle,1), " dist: ", round(linearDistance,2), " speeds: ", round(linearizedSpeeds[0],1), round(linearizedSpeeds[1],1))

        #Checks to make sure robot is within the exit windows
        if abs(linearDistance) <= moveExitWindow:
            settleCounter += 1
        else:
            settleCounter = 0

        #small settle
        if settleCounter >= moveSettleCount:
            print("Done Moving")
            break

        #DOESNT WORK FOR REVERSE
        if abs(linearDistance) <= headingLockRadius and abs(targetAngle - previousTargetAngle) > 120:
            print("OVERSHOOT")
            break

        if brain.timer.time(MSEC)-moveStartTime > moveTimeout:
            print("Move timed out")
            break

        wait(loopPeriod, MSEC)
        telemetryCount += 1

    print(str(x) + ", " + str(y) + ", d:" + str(linearDistance) + ", t:" + str(brain.timer.time(MSEC) - moveStartTime))
    drivetrain(0,0)
    stopCondition = True
    wait(200, MSEC)
    stopCondition = False

"""

def move(dist,moveSpeedMult,trackingwheelDiamiter):
    """
    Moves the robot a certain distance in inches.
    """

    #P and D components for PID loop moving forward
    pMoveComponent = 3.8*moveSpeedMult
    dMoveComponent = 0.08*moveSpeedMult

    previousTrackingAngle = trackingWheelVertL.position(DEGREES)
    while True:

        currentTrackingAngle = trackingWheelVertL.position(DEGREES)
        deltaTrackingAngle = currentTrackingAngle-previousTrackingAngle
        

        trackDist = -deltaTrackingAngle/360*trackingwheelDiamiter*m.pi

        remainingDist = dist-trackDist

        moveSpeed = pMoveComponent*remainingDist #Proportional component moving

        moveSpeed -= dMoveComponent*velocityForward  #Derivative component moving

        

        linearizedSpeeds = linearize(moveSpeed, moveSpeed)

        drivetrain(linearizedSpeeds[0], linearizedSpeeds[1])

        if (abs(remainingDist) < 0.2 and abs(velocityForward) < 0.5):
            break

        wait(20, MSEC)
    drivetrain(0,0)

"""
Elevates the lift by spinning elevation motors to a centian angle.
angle: the angle to which the motors should spin to.
    Floating Point
"""
def elevationTo(angle):
    elevationL.spin_to_position(angle, DEGREES, 100, PERCENT, False)
    elevationR.spin_to_position(angle, DEGREES, 100, PERCENT, False)

mode = 2 #0 = comp mode #1 = calibrating pos #2 = testing path mode #3 = measure back wheel offset

def pre_autonomous():
    global mode

    # actions to do when the program starts
    brain.screen.clear_screen()
    if (comp.is_field_control() or comp.is_competition_switch()):
        mode = 0

    """
    prevInertial = inertial_1.heading(DEGREES)

    wait(1000, MSEC)
    prevInertial = inertial_1.heading(DEGREES)
    """

    if not inertial_1.installed():
        brain.screen.next_row()
        brain.screen.print("INERTIAL NOT FOUND")
        print("INERTIAL NOT FOUND on PORT7")

    inertial_1.calibrate()

    calibrateTimeout = 4000 #msec
    calibrateStartTime = brain.timer.time(MSEC)
    while inertial_1.is_calibrating():
        if brain.timer.time(MSEC)-calibrateStartTime > calibrateTimeout:
            brain.screen.next_row()
            brain.screen.print("CALIBRATION TIMED OUT")
            print("Inertial calibration timed out")
            break
        wait(50, MSEC)

    
    inertial_1.set_heading(0, DEGREES)


    brain.screen.clear_screen()
    brain.screen.print("pre auton code")

    elevationL.set_stopping(HOLD)
    elevationR.set_stopping(HOLD)

    elevationL.set_position(0, DEGREES)
    elevationR.set_position(0, DEGREES)

    #Short settle so the gyro rate reads zero before anything starts steering off it.
    wait(200, MSEC)

    controller_1.screen.print("Ready for alignment")

def autonomous():
    global drivetrainWidth

    brain.screen.clear_screen()
    brain.screen.print("autonomous code")


    #width of the drivetrain in inches (wheel to wheel)
    drivetrainWidth = 12.5
    threadPosition = Thread(position, (0, 0, 2.0, -4))

    if mode == 0 or mode == 2:
        mode0Code() 
    elif mode == 1:    
        mode1Code()
    elif mode == 3:    
        mode3Code()
        
    
    

def user_control():
    brain.screen.clear_screen()
    # place driver control in this while loop
    while True:
        wait(20, MSEC)

# create competition instance
comp = Competition(user_control, autonomous)
pre_autonomous()



"""
PATH AND MODES CODE
----------------------------------------------------------
"""



def mode0Code():
    global drivetrainWidth
    global velocityForward
    global stopCondition
    global distanceLeft

    motorFL.set_stopping(HOLD)
    motorFR.set_stopping(HOLD)
    motorBL.set_stopping(HOLD)
    motorBR.set_stopping(HOLD)
    motorML.set_stopping(HOLD)
    motorMR.set_stopping(HOLD)

    drivetrain(-20,60)
    wait(80, MSEC)
    drivetrain(-80,-40)
    wait(250, MSEC)
    drivetrain(80,80)
    wait(150, MSEC)
    drivetrain(-80,-80)
    wait(300, MSEC)
    drivetrain(80,80)
    wait(100, MSEC)
    drivetrain(0,0)
        

    elevationTo(700)
    moveToLinDW(-25,8, "forward", 8, 1)
    #Variable stop condition
    distanceLeft = 10
    while((velocityForward > 0.2 or distanceLeft > 8) and not stopCondition):
        wait(20, MSEC)

    print("Done moving to point")
    stopCondition = True

    elevationTo(200)
    wait(500, MSEC)
    digital_out_a.set(True)
    wait(200, MSEC)
    move(-5,1,2.0)
    elevationTo(200)

    moveToDW(-23,-8,-145, "forward", 8, 0.7, 0.7)
    #Variable stop condition
    distanceLeft = 10
    while((velocityForward > 0.2 or distanceLeft > 4) and not stopCondition):
        wait(20, MSEC)

    print("Done moving to point")
    stopCondition = True

    drivetrain(0,100)
    wait(300, MSEC)
    drivetrain(0,0)
    digital_out_a.set(False)
    wait(100, MSEC)
    drivetrain(0,100)
    wait(700, MSEC)
    drivetrain(0,0)

    elevationTo(1500)
    wait(100, MSEC)
    moveToLinDW(-20.0,5, "forward", 8, 0.8, 0.8)

    #Variable stop condition
    distanceLeft = 10
    while((velocityForward > 0.2 or distanceLeft > 4) and not stopCondition):
        wait(20, MSEC)

    print("Done moving to point")
    stopCondition = True

    elevationTo(800)
    wait(100, MSEC)
    digital_out_a.set(True)

    """
    drivetrain(-100,-100)
    elevationTo(270)
    wait(250, MSEC)
    drivetrain(0,0)
    wait(200, MSEC)
    """
    """
    #moveToLin(8,12, "forward", 1)
    #moveToLin(15,5, "forward", 0.9)
    moveTo(15,5, "forward", 0.7)
    digital_out_a.set(False)
    wait(200, MSEC)
    elevationTo(2000)
    moveToLinDW(18.5,5, "forward")

    distanceLeft = 10
    while((velocityForward > 0.1 or distanceLeft > 4) and not stopCondition):
        wait(20, MSEC)

    print("Done moving to point")
    stopCondition = True

    elevationTo(1000)
    wait(500, MSEC)
    digital_out_a.set(True)
    drivetrain(-100,-100)
    wait(100, MSEC)
    drivetrain(0,0)
    """

    

def mode1Code():
    while True:
        controller_1.screen.set_cursor(1,1)
        controller_1.screen.clear_line(1)
        controller_1.screen.print(str(x) + " " + str(y) + " " + str(round(velocityForward,1)))
        print(str(x) + " " + str(y) + " " + str(round(velocityForward,1)))
        wait(100, MSEC)

#Calculate offset of the back tracking wheel
def mode3Code():
    inertial_1.set_rotation(0, DEGREES)
    inertial_1.set_heading(0, DEGREES)
    while (abs(inertial_1.rotation(DEGREES)) < 179.5):
        angleLeft = (181-abs(inertial_1.rotation(DEGREES)))*0.7
        drivetrain(angleLeft,-angleLeft)
        wait(20, MSEC)

    print("Done turning, change back wheel offset by: " + str(y/2))



if mode != 0:
    print("Press button A to start autonomous")
    controller_1.screen.clear_line
    controller_1.screen.print("Press button A to start autonomous")
    while (controller_1.buttonA.pressing() == False):
        wait(20, MSEC)
    autonomous()

