# RobotModeCommand.msg
# Robot operating mode description

# Possible operating modes
string mode  # Operating mode: REST, TROT, CRAWL, STAND, etc.

# Optional: additional parameters
uint16 robot_id  # Robot identifier (if multiple robots are used)