define laser ranger(
    sensor(
        range [0.0 5.6]
        fov 90.0
        samples 90
    )
    color "blue"
    size [0.06 0.06 0.06]
    block(
        points 4
        point[0] [0 0]
        point[1] [0 1]
        point[2] [1 1]
        point[3] [1 0]
        z [0 1]
    )
)

define autobot position(
    odom_error [0.03 0.03 0.00 0.05]
    localization "odom"
    size [0.4 0.3 0.2]
    gui_nose 1
    drive "diff"
    color "black"

    # base_scan_0: front laser (0 deg)
    laser(
        pose [0.23 0.0 -0.15 0.0]
    )
    # base_scan_1: left laser (+90 deg, outward from +y side)
    laser(
        pose [0.0 0.16 -0.15 90.0]
    )
    # base_scan_2: right laser (-90 deg, outward from -y side)
    laser(
        pose [0.0 -0.16 -0.15 -90.0]
    )
)
