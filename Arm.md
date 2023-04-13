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
pid.enableContinuousInput(-180, 180);
pid.setTolerance(Constants.arm.shoulder.ALLOWED_ERROR);
```
Additionally, to help counteract the torque exerted on the shoulder by gravity, a simple arm feedforward can be implemented, but through testing during the season, we determined that the PID alone was sufficient to maintain the angle. 
***
To make use of the motor controller, the `.calculate` method on the PID object inside of a method. In our implementation, we must also restrict how far the shoulder can travel in order to prevent a collision with the chassis. Ideally, this should lay within the motor controller, but an implementation in the method is sufficient as well. Here is the implementation of the software limits in the method that sets the angle of the shoulder. 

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
