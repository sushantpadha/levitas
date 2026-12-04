#include <math.h>

#include <iostream>
using namespace std;

#define dbg(x) cout << "#" << __LINE__ << " " << #x << "=" << x << endl;
#define nl cout << endl;

const float CF = 3.14159265 / 180;  // this is as good as float can be
const short MAX_SERVO_ANGLE = 60;
const short MAX_STEERING_ANGLE = 45;
const short SIGNAL_THRESHOLD = 128;  // 0 - 255
const short L = 11;                  // Shaft to shaft length from front to back in cm
const short W = 15;                  // Shaft to shaft width from left to right in cm
const short DEL = 0;  // Distance between axes of universal joint and tyre

// define global variables from relevant functions
short servo_angle;
short status;
short speed, angle, _angle;
float r1, r2, rr, lsig, rsig;
bool state;

////////////////////////////////////////////////////////////////////////////////

float sinD(float deg) { return sin(deg * CF); }
float cosD(float deg) { return cos(deg * CF); }
float tanD(float deg) { return tan(deg * CF); }
float asinD(float val) { return asin(val) / CF; }
template <typename T>
short sgn(T val) {
    return ((val > 0) ? 1 : -1);
}

////////////////////////////////////////////////////////////////////////////////

short clamp_angle_servo(short angle) {
    return ((abs(angle) <= MAX_SERVO_ANGLE)
                ? angle
                : ((angle < 0) ? -MAX_SERVO_ANGLE : MAX_SERVO_ANGLE));
}

float scale_speed(short speed) { return ((speed / 100.0) * 255); }

short convert_to_servo_angle(short angle) {
    if (angle > 0)
        angle *= 4 / 3;
    else if (angle < 0)
        angle *= 5 / 3;
    return (clamp_angle_servo(angle) * 16 / 8 + 62);
}

////////////////////////////////////////////////////////////////////////////////

// sets the radii of the path left and right wheels will follow
void set_radii(const short _angle) {
    float r3 = (L / tanD(_angle)) - (W / 2.0);
    r1 = sqrt(L * L + r3 * r3);
    r2 = sqrt(L * L + (r3 + W) * (r3 + W));
    rr = L / sinD(_angle);
}

// sets the signals of the left and right motors
void set_signals(const short _angle) {
    if (!angle) {
        rsig = lsig = scale_speed(100);
        return;
    }
    rsig = (r1 * (lsig * rr * cosD(asinD(W * sinD(_angle) / (2 * r2)))) / r2) /
            (rr * cosD(asinD(W * sinD(_angle) / (2 * r1))));
}

// corrects for axis of tyres and universal joint being different
void correct_radii(const short _angle) {
    r1 -= DEL * cosD(asinD(W * sinD(_angle) / (2 * r1)));
    r2 += DEL * cosD(asinD(W * sinD(_angle) / (2 * r2)));
}

// used when steering angle greater than maximum set axle steering angle
void set_signals_diff_steering() {
    rsig *= 2 - float(angle) / MAX_STEERING_ANGLE;
}

////////////////////////////////////////////////////////////////////////////////

void reset_instr() {
    lsig = rsig = 0;
    servo_angle = convert_to_servo_angle(0);
}

short process_response() {
    state = true;
    // if state is off OR speed = 0
    if (!state || !speed) {
        reset_instr();
        return 0;
    }

    // calculate servo angle, and lsig as base value
    servo_angle = convert_to_servo_angle(angle);
    dbg(servo_angle);
    // Serial.printf("angle = %d, servo_angle = %d, clamped_angle = %d\n", angle,
    //               servo_angle, clamp_angle_servo(angle));
    lsig = scale_speed(speed);
    dbg(lsig); nl;


    // convert to absolute values
    short speed_sgn = sgn(speed);
    short angle_sgn = sgn(angle);
    lsig *= speed_sgn;
    angle *= angle_sgn;

    _angle = ((angle > MAX_STEERING_ANGLE) ? MAX_STEERING_ANGLE : angle);

    // perform calculations
    set_radii(_angle);
    dbg(r1); dbg(r2); dbg(rr); nl;
    correct_radii(_angle);
    dbg(r1); dbg(r2); dbg(rr); nl;
    set_signals(_angle);
    dbg(lsig); dbg(rsig); dbg(r1); dbg(r2); dbg(rr); nl;


    if (angle > MAX_STEERING_ANGLE) {
        set_signals_diff_steering();
        dbg(lsig); dbg(rsig); dbg(r1); dbg(r2); dbg(rr); nl;
    }

    // reconvert to actual values
    lsig *= speed_sgn;
    rsig *= speed_sgn;
    angle *= angle_sgn;
    if (angle_sgn == -1) {
        float tmp = lsig;
        lsig = rsig;
        rsig = tmp;
    }

    lsig = short(lsig);
    rsig = short(rsig);

    return 0;
}

short send_instructions() {
    printf("Sending %f %f %d", lsig, rsig, servo_angle);

    return 0;
}

int main() {
    while (true) {
        cin >> speed >> angle;

        process_response();
        send_instructions();
        printf("\n");
    }
}
