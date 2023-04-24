# Preface
The system that scores and picks up game elements for the Charged Up game is collectively called the arm. The arm is comprised of three parts: shoulder, telescope, and wrist. The idea was inspired by a concept on Chief Delphi which was further inspired from teams like the PINK team. In the conception of the mechanism, there was debate on whether the system should be defined as one whole system or three separate systems that work together. As the arm was programmed, it became three separate mechanisms, with an eventual plan to make them whole again. Let it be noted that none of the system component's mechanical design was sufficient to counteract the torque exerted on the system by gravity. 

# Three Separate Systems
## Shoulder
The shoulder pivots on the A-frame and is controlled via two Neos on a 132.741 to 1 gear ratio. Since the motors work in unison, we can designate one as the leader and the other as the follower. The characteristics of the leader will be automatically applied to the follower. The angle of the shoulder is read by its CANCoder. 

Let us define the devices for the shoulder. 
```java
private CSP_SparkMax leader = new CSP_SparkMax(Constants.ids.SHOULDER_LEADER);
private CSP_SparkMax follower = new CSP_SparkMax(Constants.ids.SHOULDER_FOLLOWER);
private WPI_CANCoder encoder = new WPI_CANCoder(Constants.ids.SHOULDER_ENCODER);
```

Now that the device objects are created, it needs to be configured
```java
// configs for the encoder 
encoder.configFactoryDefault();
encoder.clearStickyFaults();
encoder.configAbsoluteSensorRange(AbsoluteSensorRange.Signed_PlusMinus180);
encoder.setPosition(0.0);
encoder.configSensorDirection(false);
encoder.configMagnetOffset(-Constants.arm.shoulder.ZERO);

// configs for the leader
leader.setScalar(1 / Constants.arm.shoulder.ROTATIONS_PER_DEGREE);
leader.setInverted(true);
leader.setBrake(true);
leader.setEncoder(encoder.getAbsolutePosition());

// configs for the follower
follower.setBrake(true); // extra reassurance, not sure if needed
follower.follow(leader);
```

***

The hardware is now completely set up to be controlled. This system will need a trapezoidal profiled PID controlled due to the fact that we do not want massive acceleration and deceleration that is typical with a normal PID controller because it will cause violent jerking to the rest of the robot. In addition to the typical PID values, a profiled PID also needs a maximum velocity and acceleration. 

Create the profiled PID controller object.
```java
private ProfiledPIDController pid =
   new ProfiledPIDController(
       Constants.arm.shoulder.kP,
       Constants.arm.shoulder.kI,
       Constants.arm.shoulder.kD,
       Constants.arm.shoulder.CONSTRAINTS);
```

Now the object is created, the PID needs to be configured.
```java
pid.reset(getAngle());
pid.setTolerance(Constants.arm.shoulder.ALLOWED_ERROR);
```
Additionally, to help counteract the torque exerted on the shoulder by gravity, a simple arm feedforward can be implemented, but through testing during the season, we determined that the PID alone was sufficient to maintain the angle. 
***
To make use of the motor controller, the `.calculate` method on the PID object inside of a method. 
```java
public void setAngle(double angle) {
   set(pid.calculate(getAngle(), angle);
}
```
In our implementation, we should also restrict how far the shoulder can travel in order to prevent a collision with the chassis. Ideally, this should lay within the motor controller, but an implementation in the method is sufficient as well. Unfortunately, we never got to that. However, here is the implementation of the software limits in the method that sets the angle of the shoulder. 
```java
public void setAngle(double angle) {
  if (getAngle() > Constants.arm.shoulder.UPPER_LIMIT) {
    angle = Constants.arm.shoulder.UPPER_LIMIT;
  } else if (getAngle() < Constants.arm.shoulder.LOWER_LIMIT) {
    angle = Constants.arm.shoulder.LOWER_LIMIT;
  }

  set(pid.calculate(getAngle(), angle));
}
```
Previously, the implementation laid within the `set(double percent)` method in the shoulder class. Upon reaching the limit angle, the `percent` would set to be `0.0`. Although this seems right at first, when there is zero power sent to the motors, the shoulder would droop due to its inability to hold up against gravity. Thus, the point would be reached and power would be eliminated, but the gravitational force would cause it to continue past the point. 

The last important feature of the shoulder class is the `setFlip(boolean isFlipped)` method. Since the shoulder is made to pick up pieces on both sides of the robot, there needs to be a variable that describes if it is flipped or not. This variable has to be a class variable that changes when it is set to be flipped or not. In addition, it needs to be accessed by other classes to change the setpoints of each part of the arm depending on if it is flipped. 

```java
private boolean isFlipped;

public void setFlip(boolean isFlipped) {
  this.isFlipped = isFlipped;
}

public boolean getIsFlipped() {
  return isFlipped;
}
```
## Wrist 
The wrist is extremely similar to the shoulder since it seems to go to a specific angle. The wrist is controlled by a Neo550 that is on a 100 to 1 gear ratio. The current angle used to be read by a CANCoder, but after inconsistencies with its positioning, it was removed and replaced with the Neo550's internal encoder. As a result, at the beginning of ever match, the wrist had to be "zeroed" at its maximum point facing the front of the robot. 

Let us define the hardware of the wrist.
```java
private CSP_SparkMax motor = new CSP_SparkMax(Constants.ids.WRIST);
```
Now that the device object is made, it needs to be configured. 
```java
motor.setScalar(1 / Constants.arm.wrist.ROTATIONS_PER_DEGREE);
motor.setBrake(true);
motor.setEncoder(Constants.arm.wrist.UPPER_LIMIT);
```
***
Again, the wrist will need a profiled PID in order to prevent massive acceleration and deceleration that could potentially harm the wrist. 
```java
private ProfiledPIDController pid =
    new ProfiledPIDController(
        Constants.arm.wrist.kP,
        Constants.arm.wrist.kI,
        Constants.arm.wrist.kD,
        Constants.arm.wrist.CONSTRAINTS);
``` 
Then the PID needs to be configured.
```java
pid.reset(Constants.arm.wrist.UPPER_LIMIT);
pid.setTolerance(Constants.arm.wrist.ALLOWED_ERROR);
```
Ideally, we would also have a feedforward to hold itself up against gravity, but similar to the shoulder, we found that the PID alone is sufficient. 
***


## Telescope
The telescope is the primary mechanism for vertical displacement of the arm. It allows it to reach different heights in order to score the game piece. The telescope has gone through many changes throughout the duration of the season. Most importantly are the motor and gear ratio swap due to a previous lack of torque. It currently feature a REV magnetic limit switch and a Falcon 500. Although the gear ratio is not exactly known, we estimated that for ever meter that the telescope travelled, the encoder ticks would read 81920. The limit switch allows the telescope to reset its position to some known position just in case it gets off position for any reason. 

Let us define the devices for the telescope.
```java
private CSP_Falcon motor = new CSP_Falcon(Constants.ids.TELESCOPE);
private DigitalInput limitSwitch = new DigitalInput(Constants.ids.TELESCOPE_LIMIT_SWITCH);
```

Now that the device objects are made, they need to be set up. 
```java
motor.setInverted(true);
motor.setBrake(true);
motor.setEncoder(Constants.arm.telescope.LOWER_LIMIT);
motor.configForwardSoftLimitThreshold(Constants.arm.telescope.UPPER_LIMIT);
motor.configReverseSoftLimitThreshold(Constants.arm.telescope.LOWER_LIMIT);
motor.configForwardSoftLimitEnable(true);
motor.configReverseSoftLimitEnable(true);

pid.reset(0.1875);
pid.setTolerance(Constants.arm.telescope.ALLOWED_ERROR);
```
Notice that the Falcon has the `ForwardSoftLimit` and `ReverseSoftLimit` configured. These serve as the software limits for the telescope system, but their implementation could also lie in the `setPosition` method similar to the wrist and the shoulder. 
***