# Preface
The system that scores and picks up game elements for the Charged Up game is collectively called the arm. The arm is comprised of three parts: shoulder, telescope, and wrist. The idea was inspired by a concept on Chief Delphi which was further inspired from teams like the PINK team. In the conception of the mechanism, there was debate on whether the system should be defined as one whole system or three separate systems that work together. As the arm was programmed, it became three separate mechanisms, with an eventual plan to make them whole again. 

# Three Separate Systems
## Shoulder
The shoulder pivots on the A-frame and is controlled via two Neos on a 132.741 to 1 gear ratio. Since the motors work in unison, we can designate one as the leader and the other as the follower. The angle of the shoulder is read by its CANCoder. 
Let us define the devices for the shoulder. 
```
private CSP_SparkMax leader = new CSP_SparkMax(Constants.ids.SHOULDER_LEADER);
private CSP_SparkMax follower = new CSP_SparkMax(Constants.ids.SHOULDER_FOLLOWER);
private WPI_CANCoder encoder = new WPI_CANCoder(Constants.ids.SHOULDER_ENCODER);
```


