#pragma once

namespace servo_config {
inline bool mismatch(int min_angle,int max_angle,int phase,int mode) {
    // Negative reads mean no valid reply, not a value stored in the servo.
    return (min_angle>=0 && min_angle!=0) || (max_angle>=0 && max_angle!=0) ||
           (phase>=0 && phase!=0x7D) || (mode>=0 && mode!=0);
}
inline bool ready(bool pinged,int min_angle,int max_angle,int phase,int mode) {
    return pinged && min_angle==0 && max_angle==0 && phase==0x7D && mode==0;
}
} // namespace servo_config
