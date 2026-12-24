ok claude, today we will steal the moon. But before we do that, we need a camera gible to capture the moon. 

To do that, we have devloped a gimble. And the code for that is in: /home/chase/Desktop/turret

Our job is to implement pitch and yaw control. The motors drivers are mjbots r411s. An example project for a inverted pendulum blaence bot is placed: /home/chase/Desktop/balance

use it as a refrence to undertand how to use the motors. both motors are connted to the pi3hat by mjbots can fd port 1. 

note the wiring is different so your start up should look like
```
toptions.servo_map[1] = 1;
toptions.servo_map[2] = 1;
```

you want to connect to a ps4 controller, a pair of basler cameras, and a min camera (you can igore this now). The cameras are not connected yet, however we should have the functionality to connect to them. 

The corntroller has a controller.cpp class you can use or not. The basler cameras inteded to do stereo vision. But you want to use their full capebality, ie ROI to get the maxium frame rate. So have support for this, and make sure its extendable. 

The gimble is currently on the test bed and can not move too freely, limit all movements for -0.5 to 0.5 of a full rotation. 

The main camera is just soemthing you give a pwm signel to, current code shows you how to do it. 

Your job is to implement these requiremnts. 