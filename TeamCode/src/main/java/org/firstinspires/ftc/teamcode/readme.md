# Readme

## Description of the current code

The current code is able to drive the chassis. On top of that, it
is able to turn on and off the intake using the press of the button
**X**. The canons are also coded with a PID loop in them such that the shots are consistent
between balls. Furthermore, there is a transfer coded so that we can get balls from the 
filter up to the canons. It also serves as a holder so that balls don't fall down
the tube back down to the filter.

---

## Controller Buttons

There will be 2 controllers: controller 1 is purely focused on the movement of the bot, and
controller 2 will purely be based on the features of the bot such as intake and canon.

**Side Note: All these controls are in Xbox controller terms, their buttons are:**
**A  = Bottom Button**
**X = Left Button**
**B = Right Button**
**Y = Top Button**
**Everything else stays the same between PS and Xbox controllers.**

---

## Auto

For the auto, there will be two scenarios either we start with the hive facing
our way or we start with the hive not facing our way. Firstly, if we start
if the hive facing our way, the auto will do these steps: It will unload,
then it will go get the garden, then it will unload again to assure tip, and 
then it will go park. Secondly, if the hive is not facing our way, when
we start, then the auto will follow these steps: It will wait until the hive 
has tipped with a time delay, then it will unload, then it will go park.

### Controller 1
    Left Joystick - Movement
    Right Joystick - Rotation
    A - Auto Aim

### Controller 2
    A - Intake
    X - Transfer on
    Y - Canons on
