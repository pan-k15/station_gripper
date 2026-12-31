# State of the vacuum gripper, published by the simulated or the real gripper.
std_msgs/Header header
bool vacuum_on                  # vacuum valve open
bool release_on                 # release (blow-off) valve open
float32 pressure_kpa            # gauge pressure at the cups, negative = vacuum
bool gripped                    # pressure_kpa is below the grip threshold (-40 kPa by default)
