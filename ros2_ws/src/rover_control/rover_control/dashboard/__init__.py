"""The telemetry dashboard of the rover: `ros2 run rover_control dashboard`.

It is built from parts that know nothing of each other:

    model.py     what is shown, as plain words and numbers taken from the teleop node. No Qt, no ROS.
    smooth.py    numbers that glide to their target instead of jumping. No Qt, no ROS.
    theme.py     colours and type sizes: change the look here
    canvas.py    the few drawing strokes every panel uses (text, badge, bar, rule)
    panels/      one file per panel; a panel draws itself into the rectangle it is given
    window.py    the window: keys, the 60 pictures a second, and LAYOUT, the list that says which panel
                 goes where. Adding a panel = one new file in panels/ and one line in LAYOUT.

Driving, arming and the link to the Teensy are not in here: they are the teleop node's (teleop_key.py), so
the dashboard and the small driving window behave the same.
"""
