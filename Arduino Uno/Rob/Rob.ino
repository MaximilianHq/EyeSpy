#include <ServoEasing.hpp>
#include <Optional.h>
#include <SoftwareSerial.h>

#define SERVO1 2
#define SERVO2 3
#define SERVO3 4
#define SERVO4 5
#define SERVO5 6

#define BAUD_UART 9600

// ===== UART COMM =====
SoftwareSerial UART(A1, A2); // (RX,TX)

struct __attribute__((packed)) Packet
{
    uint8_t start;    // start byte [$]
    uint8_t name;     // detected face
    int16_t err_x;    // distance face from center
    int16_t err_y;    // distance face from center
    int16_t dist;     // distance face <-> camera
    uint8_t checksum; // validation
};

// ====== SERVOS ======
class ServoEasy : public ServoEasing
{
public:
    ServoEasy(float offset = 0.0f, float angle_min = 0.0f, float angle_max = 180.0f, bool inverted = false)
        : angle_offset(offset), angle_min(angle_min), angle_max(angle_max), inverted(inverted) {}

    void setOffset(float offset) { angle_offset = offset; }

    // degrees/s (default)
    void setEaseTo(float angle, float speed) { ServoEasing::setEaseTo(processAngle(angle), speed); }
    void startEaseTo(float angle, float speed) { ServoEasing::startEaseTo(processAngle(angle), speed); }
    // duration [ms]
    void setEaseTo(float angle, uint32_t duration) { ServoEasing::setEaseToD(processAngle(angle), duration); }
    void startEaseTo(float angle, uint32_t duration) { ServoEasing::startEaseTo(processAngle(angle), duration); }

    float unprocessAngle(float angle)
    {
        if (inverted)
            angle = angle_min + angle_max - angle;
        angle -= angle_offset;
        return angle;
    }

private:
    float processAngle(float angle)
    {
        angle += angle_offset;
        angle = constrain(angle, angle_min, angle_max);
        if (inverted)
            angle = angle_min + angle_max - angle;
        return angle;
    }

    float angle_offset;
    float angle_min;
    float angle_max;
    bool inverted;
};

ServoEasy s1(-5, 0, 180, false);
ServoEasy s2(10, 0, 180, false);
ServoEasy s3(45, 0, 180, false);
ServoEasy s4(-10, 0, 180, true);
ServoEasy s5(10, 0, 180, false);

struct Angles
{
    float s1;
    float s2;
    float s3;
    float s4;
    float s5;
};

// ===== COORDINATES =====
struct Point
{
    float x;
    float y;
    float z;
};

Point pos_current, pos_start, pos_end;

const unsigned int NO_DETECT_TIMEOUT = 8000; // camera input watchdog
unsigned long last_path_update;              // camera input timer
unsigned long last_home_time = 0;            // home position delay
const Point pos_home = {0, 200, 250};        // return position

const float LEN_ARM1 = 200; // lower arm length
const float LEN_ARM2 = 200; // upper arm length

// ===== PARAMS =====
const int WANTED_DIST = 500;                   // target distance[mm] face <-> camera
const int DEADZONE_Y = 50;                     // Y-axis deadzone
const float FEEDBACK_MULTIPLIER_Y = 1 / 3.0f;  // camera feedback multiplier
const float FEEDBACK_MULTIPLIER_XY = 1 / 5.0f; // camera feedback multiplier
const float SERVO_SPEED = 100;                 // servo movement speed ms (should match camera fps)

// ===== PROTOTYPES =====
float rad2deg(const float val);                                // radian to degrees conversion
float deg2rad(const float val);                                // deg to radian conversion
Angles getAngles(const float x, const float y, const float z); // inverse kinematics implementation
Point getPosition(const Angles &ang);                          // forward kinematics for current position
void generatePath(const Packet &pkt);                          // generate target position with camera feedback
void updateMotion();                                           // update motion
void goHome();                                                 // move to default position
Optional<Packet> readPort();                                   // read uart port

// ===== SETUP =====
void setup()
{
    Serial.begin(9600);
    UART.begin(BAUD_UART);

    pos_current = pos_home;
    pos_start = pos_current;
    pos_end = pos_current;

    Angles setup_angles = getAngles(pos_home.x, pos_home.y, pos_home.z);

    Serial.println("Attaching Servos...");
    s1.attach(SERVO1, setup_angles.s1);
    s2.attach(SERVO2, setup_angles.s2);
    s3.attach(SERVO3, setup_angles.s3);
    s4.attach(SERVO4, setup_angles.s4);
    s5.attach(SERVO5, setup_angles.s5);

    // s1.setEasingType(EASE_CUBIC_IN_OUT);
    // s2.setEasingType(EASE_CUBIC_IN_OUT);
    // s3.setEasingType(EASE_CUBIC_IN_OUT);
    // s4.setEasingType(EASE_CUBIC_IN_OUT);
    // s5.setEasingType(EASE_CUBIC_IN_OUT);

    enableServoEasingInterrupt();

    goHome();

    Serial.println("Setup finished");
}

// ===== LOOP =====
void loop()
{
    Optional<Packet> opt_pkt = readPort();
    unsigned long now = millis();

    if (opt_pkt.hasValue())
    {
        Packet pkt = opt_pkt.getValue();
        last_path_update = now;
        generatePath(pkt);
        updateMotion();
    }

    // feedback watchdog
    if (now - last_path_update > NO_DETECT_TIMEOUT &&
        now - last_home_time > NO_DETECT_TIMEOUT)
    {

        goHome();
        last_home_time = now;
    }
}

// ===== FUNCTIONS =====

float rad2deg(const float val)
{
    return val * 180.0f / PI;
}

float deg2rad(const float val)
{
    return val * PI / 180.0f;
}

Angles getAngles(const float x, const float y, const float z)
{
    float r = sqrt(x * x + y * y);
    float h = sqrt(r * r + z * z);

    float arg = h / (LEN_ARM1 + LEN_ARM2);
    if (arg > 1.0)
        arg = 1.0;
    if (arg < -1.0)
        arg = -1.0;

    float a = atan2(z, r);
    float b = acos(arg);

    float ang_s1 = atan2(y, x);
    if (fabs(ang_s1) < 1e-3)
        ang_s1 = PI / 2;

    float ang_s2 = a + b;
    float ang_s3 = PI / 2 - 2 * b;
    float ang_s4 = PI - ang_s2 - ang_s3;

    Angles angles;
    angles.s1 = rad2deg(ang_s1);
    angles.s2 = rad2deg(ang_s2);
    angles.s3 = rad2deg(ang_s3);
    angles.s4 = rad2deg(ang_s4);
    angles.s5 = angles.s1;
    return angles;
}

Point getPosition(const Angles &ang)
{
    float ang_s1 = deg2rad(s1.unprocessAngle(ang.s1));
    float ang_s2 = deg2rad(s2.unprocessAngle(ang.s2));
    float ang_s3 = deg2rad(s3.unprocessAngle(ang.s3));

    // Plan vy: först beräkna r (projektionen på xy) och z-höjden
    float r = LEN_ARM1 * cos(ang_s2) + LEN_ARM2 * sin(ang_s2 + ang_s3); // s3 är inre vinkel, subtraheras
    float z = LEN_ARM1 * sin(ang_s2) - LEN_ARM2 * cos(ang_s2 + ang_s3);

    // Rotera r i xy-planet enligt s1
    float x = r * cos(ang_s1);
    float y = r * sin(ang_s1);

    Point p;
    p.x = x;
    p.y = y;
    p.z = z;

    Serial.println(String("Current position: x = ") +
                   p.x + " y = " + p.y + " ");
    return p;
}

void generatePath(const Packet &pkt)
{
    Angles ang_current{
        s1.getCurrentAngle(),
        s2.getCurrentAngle(),
        s3.getCurrentAngle(),
        s4.getCurrentAngle(),
        s5.getCurrentAngle()};
    pos_current = getPosition(ang_current);

    Point end;
    end.y = max(DEADZONE_Y, pos_current.y + (pkt.dist - WANTED_DIST) * FEEDBACK_MULTIPLIER_Y);

    float factor = pkt.dist / (float)WANTED_DIST;
    float spd_xz = factor * FEEDBACK_MULTIPLIER_XY;
    end.x = pos_current.x + pkt.err_x * spd_xz;
    end.z = pos_current.z + pkt.err_y * spd_xz;

    pos_start = pos_current;
    pos_end = end;

    Serial.println("Ny bana -> (" +
                   String(pos_start.x) + ", " +
                   String(pos_start.y) + ", " +
                   String(pos_start.z) + ") → (" +
                   String(end.x) + ", " +
                   String(end.y) + ", " +
                   String(end.z) + ")");
}

void updateMotion()
{
    Angles a = getAngles(pos_end.x, pos_end.y, pos_end.z);
    s1.setEaseTo(a.s1, (uint32_t)SERVO_SPEED);
    s2.setEaseTo(a.s2, (uint32_t)SERVO_SPEED);
    s3.setEaseTo(a.s3, (uint32_t)SERVO_SPEED);
    s4.setEaseTo(a.s4, (uint32_t)SERVO_SPEED);
    s5.setEaseTo(a.s5, (uint32_t)SERVO_SPEED);

    synchronizeAllServosAndStartInterrupt();

    Serial.println(String("Angles: S1=") + a.s1 +
                   " S2=" + a.s2 +
                   " S3=" + a.s3 +
                   " S4=" + a.s4 +
                   " S5=" + a.s5);
}

void goHome()
{
    Serial.println("Ingen data på 8 s -> hemposition");
    Angles home_ang = getAngles(pos_home.x, pos_home.y, pos_home.z);

    s1.setEaseTo(home_ang.s1, SERVO_SPEED);
    s2.setEaseTo(home_ang.s2, (uint32_t)s1.mMillisForCompleteMove);
    s3.setEaseTo(home_ang.s3, (uint32_t)s1.mMillisForCompleteMove);
    s4.setEaseTo(home_ang.s4, (uint32_t)s1.mMillisForCompleteMove);
    s5.setEaseTo(home_ang.s5, (uint32_t)s1.mMillisForCompleteMove);

    synchronizeAllServosStartAndWaitForAllServosToStop();
}

Optional<Packet> readPort()
{
    while (UART.available())
    {
        if (UART.peek() != '$')
        {
            UART.read(); // kasta skräp
            continue;
        }

        if (UART.available() < sizeof(Packet))
        {
            return Optional<Packet>(); // vänta tills hela paketet finns
        }

        Packet pkt;
        int n = UART.readBytes((char *)&pkt, sizeof(Packet));
        if (n != sizeof(Packet))
        {
            return Optional<Packet>(); // ofullständigt paket
        }

        // checksumkontroll
        uint8_t sum = 0;
        const uint8_t *bytes = (const uint8_t *)&pkt;
        for (size_t i = 1; i < sizeof(Packet) - 1; i++)
        {
            sum += bytes[i];
        }
        if (sum != pkt.checksum)
        {
            Serial.println("Checksum FAIL");
            continue;
        }

        Serial.println(String("Name: ") + char(pkt.name));
        Serial.println(String("ErrX: ") + pkt.err_x);
        Serial.println(String("ErrY: ") + pkt.err_y);
        Serial.println(String("Distance: ") + pkt.dist);
        return Optional<Packet>(pkt);
    }
    return Optional<Packet>();
}
