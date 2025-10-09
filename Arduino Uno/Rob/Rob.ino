#include <Servo.h>
#include <math.h>
#include <Optional.h>
#include <SoftwareSerial.h>

#define SERVO1 2
#define SERVO2 3
#define SERVO3 4
#define SERVO4 5
#define SERVO5 6

#define BAUD_UART 9600

SoftwareSerial UART(A1, A2); // RX, TX (välj två digitalpinnar)

struct __attribute__((packed)) Packet
{
    uint8_t start;
    uint8_t name;
    int16_t err_x;
    int16_t err_y;
    int16_t dist;
    uint8_t checksum;
};

Packet pkt;

// ====== Servo-klass ======
class CustomServo
{
public:
    Servo servo;
    float angle_offset;
    float angle_current;
    float angle_max;
    float angle_min;

    CustomServo(float angle_min, float angle_max, float angle_offset = 0, float angle = 90)
        : angle_offset(angle_offset), angle_current(angle),
          angle_max(angle_max), angle_min(angle_min) {}

    void attach(int pin)
    {
        servo.attach(pin);
        write(angle_current);
    }

    void write(float ang)
    {
        float output = ang + angle_offset;                // lägg till offset först
        output = constrain(output, angle_min, angle_max); // begränsa inom servoområdet
        servo.write(output);
        angle_current = ang; // spara “logiskt” värde (utan offset)
    }
};

CustomServo s1(0, 180);
CustomServo s2(0, 180, 10);
CustomServo s3(0, 180, 45);
CustomServo s4(0, 180, -40);
CustomServo s5(0, 180, 0);

float L1 = 20.0;
float L2 = 20.0;

struct Angles
{
    float s1;
    float s2;
    float s3;
    float s4;
    float s5;
};

struct Point
{
    float x;
    float y;
    float z;
};

const Angles home_pos = {90, 90, 45, 45, 90};

// ==== rörelseparametrar ====
const int MAX_STEPS = 5;
Point currentStart, currentEnd;
Point currentPos; // <- där vi faktiskt befinner oss just nu
int stepCount = MAX_STEPS;
int currentStep = 0;
bool motionActive = false;
unsigned long lastStepTime = 0;
const unsigned long STEP_DELAY = 0; // 0.05 s mellan steg
unsigned long lastPathUpdate = 0;
const unsigned long PATH_INTERVAL = 1000; // ny bana var 0.5 s
const int WANTED_DIST = 50;
static float prev_s1 = 90;      // spara föregående vinkel
const float DEADZONE_CM = 5.0;  // radie i cm runt origo
const float MAX_DELTA_S1 = 5.0; // max vinkeländring i grader
const int NO_DETECT_TIMEOUT = 8000;

// ===== hjälpfunktioner =====
Angles get_angles(float x, float y, float z)
{
    Angles angles;
    float r = sqrt(x * x + y * y);
    float h = sqrt(r * r + z * z);
    float a = atan2(z, r);

    float arg = h / (2 * L1);
    if (arg > 1.0)
        arg = 1.0;
    if (arg < -1.0)
        arg = -1.0;
    float b = acos(arg);

    angles.s1 = atan2(y, x) * 180.0 / PI;
    if (fabs(angles.s1) < 1e-3)
        angles.s1 = 90;

    // === NYTT: stabilisering av S1 ===

    // deadzone: om nära origo -> håll kvar föregående vinkel
    if (r < DEADZONE_CM)
    {
        angles.s1 = prev_s1;
    }

    // max tillåten förändring per steg
    float delta = angles.s1 - prev_s1;
    if (delta > MAX_DELTA_S1)
    {
        angles.s1 = prev_s1 + MAX_DELTA_S1;
    }
    else if (delta < -MAX_DELTA_S1)
    {
        angles.s1 = prev_s1 - MAX_DELTA_S1;
    }

    prev_s1 = angles.s1; // uppdatera
    // === SLUT NYTT ===

    angles.s2 = constrain((a + b) * 180.0 / PI, 0, 180);
    angles.s3 = constrain((PI / 2 - 2 * b) * 180.0 / PI, 0, 180);
    float ang_s4 = 180 - angles.s2 - angles.s3;
    angles.s4 = map(ang_s4, 0, 180, 180, 0); // inverted
    angles.s5 = angles.s1;
    return angles;
}

// ===== generera bana (från aktuell position!) =====
void generatePath(Packet pkt)
{
    currentStart = currentPos; // börja där vi faktiskt är
    Point end;
    end.y = currentPos.y + (pkt.dist - WANTED_DIST) / 3;
    if (end.y < 5)
    {
        end.y = 5;
    }
    int base_div = 30;
    float factor = pkt.dist / (float)WANTED_DIST;
    // blir >1 om pkt.dist < WANTED_DIST

    int div_xy = base_div * factor;
    // större nämnare när distansen är liten → mindre rörelse

    end.x = currentPos.x + pkt.err_x / base_div;
    end.z = currentPos.z + pkt.err_y / base_div;

    currentEnd = end;
    currentStep = 0;
    motionActive = true;

    Serial.print("Ny bana -> ");
    Serial.print("(");
    Serial.print(currentStart.x);
    Serial.print(", ");
    Serial.print(currentStart.y);
    Serial.print(", ");
    Serial.print(currentStart.z);
    Serial.print(") → (");
    Serial.print(end.x);
    Serial.print(", ");
    Serial.print(end.y);
    Serial.print(", ");
    Serial.print(end.z);
    Serial.println(")");
}

// ===== kör kontinuerlig rörelse =====
void updateMotion()
{
    if (!motionActive)
        return;

    unsigned long now = millis();
    if (now - lastStepTime < STEP_DELAY)
        return; // 50 ms mellan steg
    lastStepTime = now;

    float t = (float)currentStep / (stepCount - 1);
    currentPos.x = currentStart.x + t * (currentEnd.x - currentStart.x);
    currentPos.y = currentStart.y + t * (currentEnd.y - currentStart.y);
    currentPos.z = currentStart.z + t * (currentEnd.z - currentStart.z);

    Angles a = get_angles(currentPos.x, currentPos.y, currentPos.z);
    s1.write(a.s1);
    s2.write(a.s2);
    s3.write(a.s3);
    s4.write(a.s4);
    s5.write(a.s5);

    Serial.print("Steg ");
    Serial.print(currentStep);
    Serial.print(": X=");
    Serial.print(currentPos.x);
    Serial.print(" Y=");
    Serial.print(currentPos.y);
    Serial.print(" Z=");
    Serial.print(currentPos.z);
    Serial.print(" | S1=");
    Serial.print(a.s1);
    Serial.print(" S2=");
    Serial.print(a.s2);
    Serial.print(" S3=");
    Serial.println(a.s3);
    Serial.print(" S4=");
    Serial.println(a.s4);

    currentStep++;
    if (currentStep >= stepCount)
    {
        // sluta inte helt — håll positionen tills nästa bana kommer
        motionActive = false;
    }
}

void setup()
{
    Serial.begin(9600);
    UART.begin(BAUD_UART);
    s1.attach(SERVO1);
    s2.attach(SERVO2);
    s3.attach(SERVO3);
    s4.attach(SERVO4);
    s5.attach(SERVO5);

    // initposition
    currentPos = {0, 20, 25};
    currentStart = currentPos;
    currentEnd = currentPos;

    Serial.println("Reaktiv rörelse redo (ny bana = direkt ny riktning)");
    s1.write(90);
    s2.write(90);
    s3.write(0);
    s4.write(90);
    s5.write(90);
}

Optional<Packet> read_port()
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

        // checksumkontroll: summera alla bytes utom start
        uint8_t sum = 0;
        const uint8_t *bytes = (const uint8_t *)&pkt;
        for (size_t i = 1; i < sizeof(Packet) - 1; i++)
        {
            sum += bytes[i];
        }
        if (sum != pkt.checksum)
        {
            Serial.println("Checksum FAIL");
            continue; // kasta och försök igen
        }

        // här är paketet giltigt
        Serial.println(String("Name: ") + pkt.name);
        Serial.println(String("ErrX: ") + pkt.err_x);
        Serial.println(String("ErrY: ") + pkt.err_y);
        Serial.println(String("Distance: ") + pkt.dist);
        return Optional<Packet>(pkt);
    }
    return Optional<Packet>();
}

void goHome()
{
    Serial.println("Ingen data på 8 s -> hemposition");
    s1.write(home_pos.s1);
    s2.write(home_pos.s2);
    s3.write(home_pos.s3);
    s4.write(home_pos.s4);
    s5.write(home_pos.s5);
    motionActive = false; // stoppa ev. pågående bana
}

void loop()
{
    Optional<Packet> opt_pkt = read_port();

    unsigned long now = millis();
    updateMotion();

    if (opt_pkt.hasValue())
    {
        Serial.println("Got packet");
        Packet pkt = opt_pkt.getValue();
        lastPathUpdate = now;
        generatePath(pkt);
    }

    // nytt: gå hem via funktion
    if (now - lastPathUpdate > NO_DETECT_TIMEOUT)
    {
        goHome();
    }
}
