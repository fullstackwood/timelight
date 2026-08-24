#include <SimpleFOC.h>
#include <FastLED.h>
#include <math.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <time.h>


// ==================================================
// Communications
// ==================================================

// Set false to run without USB serial. Serial is only a command/debug
// interface; motor operation does not depend on a serial connection.
constexpr bool ENABLE_SERIAL = true;
constexpr uint32_t SERIAL_BAUD = 115200;

// Wi-Fi credentials. Fill these in for your network.
constexpr char WIFI_SSID[] = "xxx";
constexpr char WIFI_PASSWORD[] = "xxx";
const char* hostname = "TimeLight";

// MQTT broker settings. Change these to match the broker used by
// Home Assistant. Leave MQTT_USERNAME / MQTT_PASSWORD empty if the
// broker allows anonymous connections.
constexpr char MQTT_HOST[] = "192.168.x.x";
constexpr uint16_t MQTT_PORT = 1883;
constexpr char MQTT_USERNAME[] = "";
constexpr char MQTT_PASSWORD[] = "";

// Home Assistant MQTT discovery prefix. The Home Assistant default is
// "homeassistant", and the discovery config topics below are published
// retained so the entities reappear after a Home Assistant restart.
constexpr char HA_DISCOVERY_PREFIX[] = "homeassistant";
constexpr char MQTT_NODE_ID[] = "timelight";
constexpr char MQTT_CLIENT_ID[] = "timelight-esp32";
constexpr char MQTT_BASE_TOPIC[] = "timelight";

constexpr unsigned long WIFI_RECONNECT_INTERVAL_MS = 10000;
constexpr unsigned long MQTT_RECONNECT_INTERVAL_MS = 5000;
constexpr unsigned long MQTT_STATE_PUBLISH_INTERVAL_MS = 5000;

// NTP clock. Cycle timing is driven from Unix time so Hour/Minute modes
// stay aligned to real wall-clock boundaries rather than millis().
constexpr char NTP_SERVER_1[] = "pool.ntp.org";
constexpr char NTP_SERVER_2[] = "time.nist.gov";
constexpr time_t NTP_VALID_EPOCH = 1700000000;

WiFiClient wifiClient;
PubSubClient mqttClient(wifiClient);
unsigned long lastWifiReconnectAttempt = 0;
unsigned long lastMqttReconnectAttempt = 0;
unsigned long lastMqttStatePublishAt = 0;
float mqttManualRPM = 10.0f;

// ==================================================
// Mechanical configuration
// ==================================================

// Linear travel per motor revolution.
// All distance values below use the same unit: millimetres.
constexpr float DISTANCE_PER_REV_MM = 11.7f;

// Maximum downward travel from the logical top.
constexpr float MAX_DISTANCE_FROM_TOP_MM = 82.0f;

// Logical top position below the physical limit switch.
constexpr float TOP_OFFSET_BELOW_SWITCH_MM = 3.0f;

// Homing configuration.
constexpr float HOMING_RPM = 14.0f;
constexpr float HOMING_SEARCH_MARGIN_MM = 50.0f;
constexpr unsigned long HOMING_TIMEOUT_MS = 60000;

// Automatic cycle configuration.
constexpr float AUTO_RAISE_STEP_MM = 5.0f;
constexpr unsigned long AUTO_RAISE_INTERVAL_MS = 5000;
constexpr float AUTO_RAISE_RPM = 10.0f;

constexpr float AUTO_TOP_SPEED_RPM = 100.0f;
constexpr float AUTO_ACCELERATION_RPM_PER_SEC = 120.0f;

// Start reducing speed this far above the bottom.
constexpr float AUTO_DECEL_DISTANCE_MM = 5.0f;

// Small nonzero limit near the bottom.
// The angle controller brings the motor to complete rest.
constexpr float AUTO_MIN_DECEL_RPM = 5.0f;

// Rate at which the velocity limit may fall.
constexpr float AUTO_DECELERATION_RPM_PER_SEC = 120.0f;

constexpr float POSITION_TOLERANCE_RAD = 0.02f;
constexpr float BOTTOM_TRIGGER_TOLERANCE_MM = 2.0f;

// ==================================================
// Hardware
// ==================================================

BLDCMotor motor = BLDCMotor(4, 2.3);

BLDCDriver3PWM driver =
    BLDCDriver3PWM(13, 16, 27, 12);

Encoder encoder = Encoder(36, 35, 1000);

void doA()
{
    encoder.handleA();
}

void doB()
{
    encoder.handleB();
}

InlineCurrentSense current_sense =
    InlineCurrentSense(0.01f, 50.0f, 34, 32);

// Normally-open limit switch between GPIO33 and GND.
constexpr uint8_t LIMIT_SWITCH_PIN = 33;


// ==================================================
// Lighting hardware and animation
// ==================================================

#define LED_TYPE       WS2811
#define COLOR_ORDER    GRB

constexpr uint8_t NUM_CHANNELS = 6;
constexpr uint8_t RIBS_PER_CH = 3;
constexpr uint8_t LEDS_PER_RIB = 25;
constexpr uint16_t LEDS_PER_CH = RIBS_PER_CH * LEDS_PER_RIB;
constexpr uint8_t LED_BRIGHTNESS = 255;

// GPIO16 and GPIO27 from the original lighting sketch conflict with
// the motor driver's PWM outputs, so channels 3 and 4 are remapped.
constexpr uint8_t PIN_CH0 = 26;
constexpr uint8_t PIN_CH1 = 25;
constexpr uint8_t PIN_CH2 = 17;
constexpr uint8_t PIN_CH3 = 18;
constexpr uint8_t PIN_CH4 = 19;
constexpr uint8_t PIN_CH5 = 14;

CRGB leds[NUM_CHANNELS][LEDS_PER_CH];
CRGB lightColour = CRGB::White;

constexpr float LIGHT_PIXELS_PER_SECOND = 16.0f;
constexpr uint8_t LIGHT_FADE_AMOUNT = 20;
constexpr float LIGHT_TRAIL_PIXELS = 8.0f;

float lightLeaderPos = 0.0f;
uint32_t lightLastUpdateMicros = 0;
bool motorOutputEnabled = true;

// Lighting-effects state.
//
// All standalone effects use the same proven rendering model as Rib Pulse:
//   - keep only animation state (position/phase)
//   - fade the existing LED frame
//   - add bounded rib pixels through addRibLed()
//   - call FastLED.show() once per update

// Random Fade: a small number of stationary, sparse light sources.
constexpr uint8_t RANDOM_FADE_SOURCE_COUNT = 10;
constexpr uint8_t RANDOM_FADE_FRAME_FADE = 10;
constexpr float RANDOM_FADE_MIN_RATE = 0.25f;
constexpr float RANDOM_FADE_MAX_RATE = 0.65f;
constexpr uint8_t RANDOM_FADE_MIN_PEAK = 60;
constexpr uint8_t RANDOM_FADE_MAX_PEAK = 150;

struct RandomFadeSource
{
    uint8_t channel;
    uint8_t ribInChannel;
    uint8_t ribPos;
    float phase;
    float rate;
    uint8_t peak;
    bool rising;
    uint32_t darkUntilMs;
};

RandomFadeSource randomFadeSources[RANDOM_FADE_SOURCE_COUNT];
uint32_t randomFadeLastUpdateMicros = 0;

// Meteor Shower: exact fade + fractional-leader technique validated in the
// standalone no-flicker test.
constexpr uint8_t METEOR_FADE_AMOUNT = 20;
constexpr uint8_t METEOR_COUNT = 4;
constexpr float METEOR_MIN_SPEED_PPS = 7.0f;
constexpr float METEOR_MAX_SPEED_PPS = 14.0f;
constexpr float METEOR_MIN_GAP_PIXELS = 8.0f;
constexpr float METEOR_MAX_GAP_PIXELS = 45.0f;

struct MeteorState
{
    uint8_t channel;
    uint8_t ribInChannel;
    float position;
    float speed;
};

MeteorState meteors[METEOR_COUNT];
uint32_t meteorLastUpdateMicros = 0;

// Comet Ring: one fractional leader travels through all 18 ribs in sequence.
// The trail is created by fading the previous frame, exactly like Rib Pulse.
constexpr uint8_t COMET_RING_FADE_AMOUNT = 16;
constexpr float COMET_RING_SPEED_PPS = 22.0f;

// Physical clockwise channel order around the sculpture.
// Within each channel the ribs are physically ordered 0 -> 1 -> 2.
constexpr uint8_t COMET_CHANNEL_ORDER[NUM_CHANNELS] =
{
    0, 2, 5, 4, 3, 1
};

constexpr uint16_t TOTAL_RIBS = NUM_CHANNELS * RIBS_PER_CH;
constexpr uint16_t TOTAL_RING_PIXELS = TOTAL_RIBS * LEDS_PER_RIB;

float cometRingPosition = 0.0f;
uint32_t cometRingLastUpdateMicros = 0;

// Dual Rib Wave: two whole-rib waves travel in opposite directions.
// Each rib follows a smooth 0 -> peak -> 0 brightness envelope before
// the wave advances to the next physical rib.
constexpr uint16_t DUAL_WAVE_RIB_DURATION_MS = 700;
constexpr uint8_t DUAL_WAVE_PEAK = 220;
constexpr uint8_t DUAL_WAVE_FRAME_FADE = 22;
uint32_t dualWavePhaseStartedMs = 0;
uint8_t dualWaveIndexA = 0;

// ==================================================
// Machine state
// ==================================================

enum class MachineState
{
    STARTUP,
    HOMING_SEEK,
    HOMING_BACKOFF,
    READY,
    SHUTDOWN_LOCKED,
    LIGHTING_EFFECTS,
    LIMIT_FAULT,
    HOMING_FAULT,
    MOTOR_FAULT
};

enum class AutoCycleState
{
    IDLE,
    RAISING_STEP,
    WAITING_FOR_NEXT_STEP,
    PRE_DROP_LIGHTING,
    DESCENDING,
    CLOCK_POSITIONING_TOP,
    CLOCK_WAITING_DROP,
    CLOCK_RAISING,
    SHUTDOWN_DESCENT,
    LIGHTING_PULSE,
    COMPLETE
};

enum class CycleMode
{
    HOUR,
    MINUTE,
    CONTINUOUS
};

MachineState machineState = MachineState::STARTUP;
AutoCycleState autoCycleState = AutoCycleState::IDLE;

enum class OperatingMode
{
    MOTOR,
    LIGHTING_EFFECTS
};

enum class LightingEffect
{
    RIB_PULSE,
    RANDOM_FADE,
    METEOR_SHOWER,
    COMET_RING,
    DUAL_RIB_WAVE
};

OperatingMode operatingMode = OperatingMode::MOTOR;
LightingEffect lightingEffect = LightingEffect::RIB_PULSE;
CycleMode cycleMode = CycleMode::HOUR;   // requested default
bool lightingModeRequested = false;
bool safeShutdownAfterHoming = false;
bool lightingEffectRunning = false;
bool automaticCycleRunning = false;
long long clockCyclePeriodIndex = -1;
int clockRaiseStep = 0;

bool motorInitialized = false;

// Forward declarations for mode transitions used before their definitions.
void stopLightingEffectMode();
void publishMqttState(bool force = false);
void startSafeShutdown();
void enterLightingEffectsAfterShutdown();
void abortAutomaticCycle();
void startClockedDescent();
void beginClockRaisePhase();
void startAutomaticCycle();

float targetAngle = 0.0f;
float topAngle = 0.0f;
float bottomAngle = 0.0f;
float homingSearchTarget = 0.0f;
bool travelReferenceKnown = false;

unsigned long homingStartedAt = 0;
unsigned long autoStepCompletedAt = 0;
unsigned long autoLastUpdateAt = 0;

constexpr uint32_t PRE_DROP_BUILD_MS = 2000;
constexpr uint32_t PRE_DROP_FIRE_STEP_MS = 140;
constexpr uint32_t PRE_DROP_FIRE_MS =
    PRE_DROP_FIRE_STEP_MS * 2;
constexpr uint32_t PRE_DROP_FADE_OUT_MS = 140;
constexpr uint32_t PRE_DROP_TOTAL_MS =
    PRE_DROP_BUILD_MS +
    PRE_DROP_FIRE_MS +
    PRE_DROP_FADE_OUT_MS;

uint32_t preDropStartedAt = 0;
bool preDropForClockedCycle = false;

float autoCurrentRPM = 0.0f;

// ==================================================
// Limit-switch debounce
// ==================================================

constexpr unsigned long SWITCH_DEBOUNCE_MS = 25;

bool lastRawSwitchState = HIGH;
bool stableSwitchState = HIGH;
unsigned long switchChangedAt = 0;

// ==================================================
// Conversion helpers
// ==================================================

float rpmToRadiansPerSecond(float rpm)
{
    return rpm * TWO_PI / 60.0f;
}

float revolutionsToRadians(float revolutions)
{
    return revolutions * TWO_PI;
}

float distanceToRadians(float distanceMM)
{
    return distanceMM / DISTANCE_PER_REV_MM * TWO_PI;
}

float radiansToDistance(float radians)
{
    return radians / TWO_PI * DISTANCE_PER_REV_MM;
}

bool angleReached(float angle)
{
    return fabsf(motor.shaft_angle - angle) <=
           POSITION_TOLERANCE_RAD;
}

float clampFloat(float value, float minimum, float maximum)
{
    if (value < minimum)
    {
        return minimum;
    }

    if (value > maximum)
    {
        return maximum;
    }

    return value;
}

// Smooth transition from zero to one.
float smoothStep(float value)
{
    value = clampFloat(value, 0.0f, 1.0f);
    return value * value * (3.0f - 2.0f * value);
}

// ==================================================
// Limit switch
// ==================================================

bool limitSwitchActive()
{
    return digitalRead(LIMIT_SWITCH_PIN) == LOW;
}

void updateLimitSwitchLog()
{
    const bool rawState = digitalRead(LIMIT_SWITCH_PIN);
    const unsigned long now = millis();

    if (rawState != lastRawSwitchState)
    {
        lastRawSwitchState = rawState;
        switchChangedAt = now;
    }

    if ((now - switchChangedAt) >= SWITCH_DEBOUNCE_MS &&
        stableSwitchState != rawState)
    {
        stableSwitchState = rawState;

        if (stableSwitchState == LOW)
        {
            Serial.println("Limit switch clicked");
        }
        else
        {
            Serial.println("Limit switch released");
        }
    }
}

// ==================================================
// Basic motion functions
// ==================================================

void holdCurrentPosition()
{
    targetAngle = motor.shaft_angle;
    motor.move(targetAngle);
}

float clampTargetToTravel(float requestedTarget)
{
    if (requestedTarget < topAngle)
    {
        return topAngle;
    }

    if (requestedTarget > bottomAngle)
    {
        return bottomAngle;
    }

    return requestedTarget;
}

bool automaticCycleActive()
{
    return autoCycleState != AutoCycleState::IDLE &&
           autoCycleState != AutoCycleState::COMPLETE;
}

bool readyForManualMotion()
{
    if (!motorInitialized)
    {
        Serial.println("Motor is not initialized");
        return false;
    }

    if (machineState != MachineState::READY)
    {
        Serial.println("Machine is not ready. Send H to home.");
        return false;
    }

    if (automaticCycleActive())
    {
        Serial.println("Automatic cycle is active. Send X to abort.");
        return false;
    }

    return true;
}

// ==================================================
// Homing
// ==================================================

void startHoming()
{
    if (operatingMode == OperatingMode::LIGHTING_EFFECTS)
    {
        stopLightingEffectMode();
        operatingMode = OperatingMode::MOTOR;
        lightingModeRequested = false;
        machineState = MachineState::SHUTDOWN_LOCKED;
    }
    if (!motorInitialized)
    {
        Serial.println("Cannot home: motor is not initialized");
        return;
    }

    // Safe shutdown deliberately disables the motor and invalidates the
    // previous home reference. Homing is the only operation allowed to
    // re-enable the motor from that state.
    if (!motorOutputEnabled)
    {
        motor.enable();
        motorOutputEnabled = true;
        targetAngle = motor.shaft_angle;
        Serial.println("Motor enabled for homing");
    }

    autoCycleState = AutoCycleState::IDLE;
    automaticCycleRunning = false;
    clockCyclePeriodIndex = -1;
    clockRaiseStep = 0;

    motor.velocity_limit =
        rpmToRadiansPerSecond(HOMING_RPM);

    machineState = MachineState::HOMING_SEEK;
    homingStartedAt = millis();

    const float searchDistance =
        MAX_DISTANCE_FROM_TOP_MM +
        TOP_OFFSET_BELOW_SWITCH_MM +
        HOMING_SEARCH_MARGIN_MM;

    // Negative movement raises the weight.
    homingSearchTarget =
        motor.shaft_angle -
        distanceToRadians(searchDistance);

    targetAngle = homingSearchTarget;

    Serial.println("Homing: raising toward limit switch");
}

void handleHomingSwitchHit()
{
    holdCurrentPosition();

    const float physicalSwitchAngle = motor.shaft_angle;

    // Positive movement lowers the weight.
    topAngle =
        physicalSwitchAngle +
        distanceToRadians(TOP_OFFSET_BELOW_SWITCH_MM);

    bottomAngle =
        topAngle +
        distanceToRadians(MAX_DISTANCE_FROM_TOP_MM);
    travelReferenceKnown = true;

    motor.velocity_limit =
        rpmToRadiansPerSecond(HOMING_RPM);

    targetAngle = topAngle;
    machineState = MachineState::HOMING_BACKOFF;

    Serial.println("Homing: limit found");
    Serial.println("Homing: moving to logical top");
}

void updateHoming()
{
    if (machineState == MachineState::HOMING_SEEK)
    {
        // Raw input is used for the fastest possible stop.
        if (limitSwitchActive())
        {
            handleHomingSwitchHit();
            return;
        }

        if ((millis() - homingStartedAt) >
            HOMING_TIMEOUT_MS)
        {
            holdCurrentPosition();
            machineState = MachineState::HOMING_FAULT;

            Serial.println("FAULT: homing timed out");
            return;
        }

        if (angleReached(homingSearchTarget))
        {
            holdCurrentPosition();
            machineState = MachineState::HOMING_FAULT;

            Serial.println(
                "FAULT: homing search distance exhausted"
            );
        }

        return;
    }

    if (machineState == MachineState::HOMING_BACKOFF)
    {
        if (angleReached(topAngle) &&
            !limitSwitchActive())
        {
            targetAngle = topAngle;
            machineState = MachineState::READY;

            Serial.println("Homing complete");
            Serial.println("Machine ready");

            if (safeShutdownAfterHoming)
            {
                safeShutdownAfterHoming = false;

                if (lightingModeRequested)
                {
                    Serial.println("Homing complete; safe shutdown for Lighting Effects starting");
                }
                else
                {
                    Serial.println("Queued safe shutdown starting");
                }

                startSafeShutdown();
            }
            else
            {
                Serial.println("Starting selected cycle automatically");
                startAutomaticCycle();
            }
        }
    }
}

// ==================================================
// Emergency top-limit handling
// ==================================================

void checkNormalLimitSafety()
{
    if (machineState != MachineState::READY)
    {
        return;
    }

    if (!limitSwitchActive())
    {
        return;
    }

    holdCurrentPosition();

    autoCycleState = AutoCycleState::IDLE;
    machineState = MachineState::LIMIT_FAULT;

    Serial.println();
    Serial.println("FAULT: top limit switch activated");
    Serial.println("Motor stopped and holding position");
    Serial.println("Send H to re-home");
}


// ==================================================
// Lighting sequence
// ==================================================

void clearAllLightingChannels()
{
    for (uint8_t channel = 0; channel < NUM_CHANNELS; channel++)
    {
        fill_solid(leds[channel], LEDS_PER_CH, CRGB::Black);
    }
}

void fadeAllLightingChannels()
{
    for (uint8_t channel = 0; channel < NUM_CHANNELS; channel++)
    {
        fadeToBlackBy(
            leds[channel],
            LEDS_PER_CH,
            LIGHT_FADE_AMOUNT
        );
    }
}

void addRibLed(
    uint8_t channel,
    uint8_t ribInChannel,
    int ribPos,
    uint8_t brightness
)
{
    if (ribPos < 0 || ribPos >= LEDS_PER_RIB)
    {
        return;
    }

    const int ribStart = ribInChannel * LEDS_PER_RIB;
    int ledIndex;

    // This maps logical rib positions onto the alternating physical strip
    // wiring. Endpoint semantics used by explicit cues are:
    //   ribPos 0 = physical TOP
    //   ribPos LEDS_PER_RIB - 1 = physical BOTTOM
    // Directional effects may intentionally transform their animation
    // position before calling this function.
    if ((ribInChannel % 2) == 1)
    {
        ledIndex =
            ribStart + (LEDS_PER_RIB - 1 - ribPos);
    }
    else
    {
        ledIndex = ribStart + ribPos;
    }

    CRGB colour = lightColour;
    colour.nscale8_video(brightness);
    leds[channel][ledIndex] += colour;
}

void drawFractionalLeaderUp(
    uint8_t channel,
    uint8_t ribInChannel,
    float position
)
{
    const float reversedPosition =
        static_cast<float>(LEDS_PER_RIB - 1) - position;

    const int base = floorf(reversedPosition);
    const float fraction = reversedPosition - base;

    const uint8_t brightnessA =
        static_cast<uint8_t>(255.0f * (1.0f - fraction));

    const uint8_t brightnessB =
        static_cast<uint8_t>(255.0f * fraction);

    addRibLed(channel, ribInChannel, base, brightnessA);
    addRibLed(channel, ribInChannel, base + 1, brightnessB);
}

void setupLighting()
{
    FastLED.addLeds<LED_TYPE, PIN_CH0, COLOR_ORDER>(
        leds[0], LEDS_PER_CH
    );
    FastLED.addLeds<LED_TYPE, PIN_CH1, COLOR_ORDER>(
        leds[1], LEDS_PER_CH
    );
    FastLED.addLeds<LED_TYPE, PIN_CH2, COLOR_ORDER>(
        leds[2], LEDS_PER_CH
    );
    FastLED.addLeds<LED_TYPE, PIN_CH3, COLOR_ORDER>(
        leds[3], LEDS_PER_CH
    );
    FastLED.addLeds<LED_TYPE, PIN_CH4, COLOR_ORDER>(
        leds[4], LEDS_PER_CH
    );
    FastLED.addLeds<LED_TYPE, PIN_CH5, COLOR_ORDER>(
        leds[5], LEDS_PER_CH
    );

    FastLED.setBrightness(LED_BRIGHTNESS);
    clearAllLightingChannels();
    FastLED.show();
}

void stopLightingPulse()
{
    clearAllLightingChannels();
    FastLED.show();
}

void startBottomLightingPulse()
{
    // Stop commanding torque before disabling the driver output.
    targetAngle = motor.shaft_angle;
    motor.move(targetAngle);
    motor.disable();
    motorOutputEnabled = false;

    lightLeaderPos = 0.0f;
    lightLastUpdateMicros = micros();
    clearAllLightingChannels();
    FastLED.show();

    autoCycleState = AutoCycleState::LIGHTING_PULSE;

    Serial.println("Motor disabled");
    Serial.println("Upward lighting pulse started");
}

void finishBottomLightingPulse()
{
    stopLightingPulse();

    motor.enable();
    motorOutputEnabled = true;

    // The shaft may have moved while the motor was disabled. Resume from
    // the encoder's current position instead of the old bottom target.
    targetAngle = motor.shaft_angle;
    setAutoRPM(AUTO_RAISE_RPM);

    Serial.println("Lighting pulse complete");
    Serial.println("Motor re-enabled");

    if (automaticCycleRunning && clockedCycleMode())
    {
        beginClockRaisePhase();
        return;
    }

    Serial.println("Resuming continuous raising sequence");
    startNextRaiseStep();
}

void updateBottomLightingPulse()
{
    const uint32_t nowMicros = micros();
    const float elapsedSeconds =
        static_cast<float>(nowMicros - lightLastUpdateMicros) /
        1000000.0f;

    lightLastUpdateMicros = nowMicros;
    lightLeaderPos +=
        LIGHT_PIXELS_PER_SECOND * elapsedSeconds;

    fadeAllLightingChannels();

    for (uint8_t channel = 0; channel < NUM_CHANNELS; channel++)
    {
        for (
            uint8_t ribInChannel = 0;
            ribInChannel < RIBS_PER_CH;
            ribInChannel++
        )
        {
            drawFractionalLeaderUp(
                channel,
                ribInChannel,
                lightLeaderPos
            );
        }
    }

    FastLED.show();

    if (lightLeaderPos >=
        static_cast<float>(LEDS_PER_RIB) + LIGHT_TRAIL_PIXELS)
    {
        finishBottomLightingPulse();
    }
}


// ==================================================
// Standalone lighting-effects mode
// ==================================================

void startRibPulseEffect()
{
    lightLeaderPos = 0.0f;
    lightLastUpdateMicros = micros();
    clearAllLightingChannels();
    FastLED.show();
    lightingEffectRunning = true;

    Serial.println("Lighting effect started: Rib Pulse");
}

void stopLightingEffectMode()
{
    lightingEffectRunning = false;
    stopLightingPulse();
}

void updateRibPulseEffect()
{
    const uint32_t nowMicros = micros();
    const float elapsedSeconds =
        static_cast<float>(nowMicros - lightLastUpdateMicros) /
        1000000.0f;

    lightLastUpdateMicros = nowMicros;
    lightLeaderPos +=
        LIGHT_PIXELS_PER_SECOND * elapsedSeconds;

    fadeAllLightingChannels();

    for (uint8_t channel = 0; channel < NUM_CHANNELS; channel++)
    {
        for (
            uint8_t ribInChannel = 0;
            ribInChannel < RIBS_PER_CH;
            ribInChannel++
        )
        {
            drawFractionalLeaderUp(
                channel,
                ribInChannel,
                lightLeaderPos
            );
        }
    }

    FastLED.show();

    // Repeat this pulse indefinitely. Waiting until the trail has fully
    // left the rib preserves the timing/appearance of the existing pulse.
    if (lightLeaderPos >=
        static_cast<float>(LEDS_PER_RIB) + LIGHT_TRAIL_PIXELS)
    {
        lightLeaderPos = 0.0f;
        clearAllLightingChannels();
        FastLED.show();
    }
}

float effectRandomFloat(float minimum, float maximum)
{
    const float unit =
        static_cast<float>(random(0, 10001)) / 10000.0f;

    return minimum + unit * (maximum - minimum);
}

void fadeLightingChannelsBy(uint8_t amount)
{
    for (uint8_t channel = 0; channel < NUM_CHANNELS; channel++)
    {
        fadeToBlackBy(
            leds[channel],
            LEDS_PER_CH,
            amount
        );
    }
}

// ==================================================
// Random Fade
// ==================================================

void respawnRandomFadeSource(uint8_t index, bool initial)
{
    RandomFadeSource& source = randomFadeSources[index];

    source.channel = random(NUM_CHANNELS);
    source.ribInChannel = random(RIBS_PER_CH);
    source.ribPos = random(LEDS_PER_RIB);
    source.phase = 0.0f;
    source.rate = effectRandomFloat(
        RANDOM_FADE_MIN_RATE,
        RANDOM_FADE_MAX_RATE
    );
    source.peak = random8(
        RANDOM_FADE_MIN_PEAK,
        RANDOM_FADE_MAX_PEAK + 1
    );
    source.rising = true;

    const uint32_t nowMs = millis();
    source.darkUntilMs =
        nowMs +
        (initial
            ? random(0, 7000)
            : random(3000, 12000));
}

void startRandomFadeEffect()
{
    clearAllLightingChannels();

    for (uint8_t i = 0; i < RANDOM_FADE_SOURCE_COUNT; i++)
    {
        respawnRandomFadeSource(i, true);
    }

    randomFadeLastUpdateMicros = micros();
    FastLED.show();
    lightingEffectRunning = true;

    Serial.println("Lighting effect started: Random Fade");
}

void updateRandomFadeEffect()
{
    const uint32_t nowMicros = micros();
    const uint32_t nowMs = millis();

    float dt =
        static_cast<float>(
            nowMicros - randomFadeLastUpdateMicros
        ) / 1000000.0f;

    randomFadeLastUpdateMicros = nowMicros;

    if (dt > 0.05f)
    {
        dt = 0.05f;
    }

    // Proven Rib Pulse/Meteor model: fade the previous frame and add only
    // the current sources.
    fadeLightingChannelsBy(RANDOM_FADE_FRAME_FADE);

    for (uint8_t i = 0; i < RANDOM_FADE_SOURCE_COUNT; i++)
    {
        RandomFadeSource& source = randomFadeSources[i];

        if ((int32_t)(nowMs - source.darkUntilMs) < 0)
        {
            continue;
        }

        const float direction = source.rising ? 1.0f : -1.0f;
        source.phase += direction * source.rate * dt;

        if (source.rising && source.phase >= 1.0f)
        {
            source.phase = 1.0f;
            source.rising = false;
        }
        else if (!source.rising && source.phase <= 0.0f)
        {
            source.phase = 0.0f;
            respawnRandomFadeSource(i, false);
            continue;
        }

        float envelope = source.phase;
        envelope =
            envelope * envelope * (3.0f - 2.0f * envelope);

        const uint8_t level =
            static_cast<uint8_t>(
                envelope * static_cast<float>(source.peak)
            );

        addRibLed(
            source.channel,
            source.ribInChannel,
            source.ribPos,
            level
        );
    }

    FastLED.show();
}

// ==================================================
// Meteor Shower
// ==================================================

void addMeteorRibLed(
    uint8_t channel,
    uint8_t ribInChannel,
    int ribPos,
    uint8_t brightness
)
{
    // Reuse the validated physical rib mapping and bounds checks.
    addRibLed(
        channel,
        ribInChannel,
        ribPos,
        brightness
    );
}

void drawMeteorFractionalLeader(
    uint8_t channel,
    uint8_t ribInChannel,
    float position
)
{
    // Meteor direction inverted from the previous build.
    // Increasing animation position now maps directly through ribPos.
    const float meteorPosition = position;

    const int base = floorf(meteorPosition);
    const float fraction = meteorPosition - base;

    const uint8_t brightnessA =
        static_cast<uint8_t>(255.0f * (1.0f - fraction));

    const uint8_t brightnessB =
        static_cast<uint8_t>(255.0f * fraction);

    addMeteorRibLed(
        channel,
        ribInChannel,
        base,
        brightnessA
    );

    addMeteorRibLed(
        channel,
        ribInChannel,
        base + 1,
        brightnessB
    );
}

void respawnMeteor(uint8_t index, bool initial)
{
    MeteorState& meteor = meteors[index];

    meteor.channel = random(NUM_CHANNELS);
    meteor.ribInChannel = random(RIBS_PER_CH);
    meteor.speed = effectRandomFloat(
        METEOR_MIN_SPEED_PPS,
        METEOR_MAX_SPEED_PPS
    );

    if (initial)
    {
        meteor.position = effectRandomFloat(
            -METEOR_MAX_GAP_PIXELS,
            static_cast<float>(LEDS_PER_RIB - 1)
        );
    }
    else
    {
        meteor.position = -effectRandomFloat(
            METEOR_MIN_GAP_PIXELS,
            METEOR_MAX_GAP_PIXELS
        );
    }
}

void startMeteorShowerEffect()
{
    clearAllLightingChannels();

    for (uint8_t i = 0; i < METEOR_COUNT; i++)
    {
        respawnMeteor(i, true);
    }

    meteorLastUpdateMicros = micros();
    FastLED.show();
    lightingEffectRunning = true;

    Serial.println("Lighting effect started: Meteor Shower");
}

void updateMeteorShowerEffect()
{
    const uint32_t nowMicros = micros();

    float elapsedSeconds =
        static_cast<float>(
            nowMicros - meteorLastUpdateMicros
        ) / 1000000.0f;

    meteorLastUpdateMicros = nowMicros;

    if (elapsedSeconds > 0.05f)
    {
        elapsedSeconds = 0.05f;
    }

    fadeLightingChannelsBy(METEOR_FADE_AMOUNT);

    for (uint8_t i = 0; i < METEOR_COUNT; i++)
    {
        MeteorState& meteor = meteors[i];

        meteor.position +=
            meteor.speed * elapsedSeconds;

        drawMeteorFractionalLeader(
            meteor.channel,
            meteor.ribInChannel,
            meteor.position
        );

        if (meteor.position >=
            static_cast<float>(LEDS_PER_RIB) + 10.0f)
        {
            respawnMeteor(i, false);
        }
    }

    FastLED.show();
}

// ==================================================
// Comet Ring
// ==================================================

void addCometRingPixel(
    int logicalIndex,
    uint8_t brightness
)
{
    if (brightness == 0)
    {
        return;
    }

    while (logicalIndex < 0)
    {
        logicalIndex += TOTAL_RING_PIXELS;
    }

    logicalIndex %= TOTAL_RING_PIXELS;

    const uint16_t physicalRibNumber =
        logicalIndex / LEDS_PER_RIB;

    const uint8_t positionWithinRib =
        logicalIndex % LEDS_PER_RIB;

    // Follow the physical serpentine path around the sculpture:
    // rib 0 travels one way, rib 1 the opposite way, rib 2 the first way,
    // continuing down/up/down across the full 18-rib path.
    const uint8_t ribPos =
        (physicalRibNumber % 2 == 0)
            ? positionWithinRib
            : (LEDS_PER_RIB - 1 - positionWithinRib);

    const uint8_t physicalChannelSlot =
        physicalRibNumber / RIBS_PER_CH;
    const uint8_t ribInChannel =
        physicalRibNumber % RIBS_PER_CH;

    const uint8_t channel =
        COMET_CHANNEL_ORDER[physicalChannelSlot];

    // Every write goes through the same known-good bounded rib mapper.
    addRibLed(
        channel,
        ribInChannel,
        ribPos,
        brightness
    );
}

void drawCometFractionalLeader(float position)
{
    while (position < 0.0f)
    {
        position += TOTAL_RING_PIXELS;
    }

    while (position >= TOTAL_RING_PIXELS)
    {
        position -= TOTAL_RING_PIXELS;
    }

    const int base = floorf(position);
    const float fraction = position - base;

    const uint8_t brightnessA =
        static_cast<uint8_t>(255.0f * (1.0f - fraction));

    const uint8_t brightnessB =
        static_cast<uint8_t>(255.0f * fraction);

    addCometRingPixel(base, brightnessA);
    addCometRingPixel(base + 1, brightnessB);
}

void startCometRingEffect()
{
    clearAllLightingChannels();

    cometRingPosition = 0.0f;
    cometRingLastUpdateMicros = micros();

    FastLED.show();
    lightingEffectRunning = true;

    Serial.println("Lighting effect started: Comet Ring");
}

void updateCometRingEffect()
{
    const uint32_t nowMicros = micros();

    float dt =
        static_cast<float>(
            nowMicros - cometRingLastUpdateMicros
        ) / 1000000.0f;

    cometRingLastUpdateMicros = nowMicros;

    if (dt > 0.05f)
    {
        dt = 0.05f;
    }

    fadeLightingChannelsBy(COMET_RING_FADE_AMOUNT);

    cometRingPosition +=
        COMET_RING_SPEED_PPS * dt;

    while (cometRingPosition >= TOTAL_RING_PIXELS)
    {
        cometRingPosition -= TOTAL_RING_PIXELS;
    }

    drawCometFractionalLeader(cometRingPosition);

    FastLED.show();
}


void getPhysicalRibFromRingIndex(
    uint8_t physicalRibNumber,
    uint8_t& channel,
    uint8_t& ribInChannel
)
{
    physicalRibNumber %= TOTAL_RIBS;

    const uint8_t physicalChannelSlot =
        physicalRibNumber / RIBS_PER_CH;

    ribInChannel =
        physicalRibNumber % RIBS_PER_CH;

    channel =
        COMET_CHANNEL_ORDER[physicalChannelSlot];
}

void lightWholeMappedRib(
    uint8_t physicalRibNumber,
    uint8_t brightness
)
{
    uint8_t channel;
    uint8_t ribInChannel;

    getPhysicalRibFromRingIndex(
        physicalRibNumber,
        channel,
        ribInChannel
    );

    for (uint8_t ribPos = 0; ribPos < LEDS_PER_RIB; ribPos++)
    {
        addRibLed(
            channel,
            ribInChannel,
            ribPos,
            brightness
        );
    }
}

void startDualRibWaveEffect()
{
    clearAllLightingChannels();

    dualWaveIndexA = 0;
    dualWavePhaseStartedMs = millis();

    FastLED.show();
    lightingEffectRunning = true;

    Serial.println("Lighting effect started: Rib Wave");
}

void updateDualRibWaveEffect()
{
    const uint32_t nowMs = millis();
    uint32_t elapsed =
        nowMs - dualWavePhaseStartedMs;

    // Advance both waves only after the current rib has completed
    // its full fade-in/fade-out envelope.
    while (elapsed >= DUAL_WAVE_RIB_DURATION_MS)
    {
        elapsed -= DUAL_WAVE_RIB_DURATION_MS;
        dualWavePhaseStartedMs += DUAL_WAVE_RIB_DURATION_MS;

        dualWaveIndexA =
            (dualWaveIndexA + 1) % TOTAL_RIBS;
    }

    const float phase =
        static_cast<float>(elapsed) /
        static_cast<float>(DUAL_WAVE_RIB_DURATION_MS);

    // Symmetric smooth envelope:
    //   phase 0.0 -> 0 brightness
    //   phase 0.5 -> full brightness
    //   phase 1.0 -> 0 brightness
    float envelope;

    if (phase < 0.5f)
    {
        envelope = smoothStep(phase * 2.0f);
    }
    else
    {
        envelope =
            smoothStep((1.0f - phase) * 2.0f);
    }

    const uint8_t brightness =
        static_cast<uint8_t>(
            envelope * static_cast<float>(DUAL_WAVE_PEAK)
        );

    // Use the same proven no-flicker architecture as Rib Pulse/Meteor:
    // fade the existing frame, add the current wave ribs, then show once.
    fadeLightingChannelsBy(
        DUAL_WAVE_FRAME_FADE
    );

    lightWholeMappedRib(
        dualWaveIndexA,
        brightness
    );

    FastLED.show();
}

void startSelectedLightingEffect()
{
    switch (lightingEffect)
    {
        case LightingEffect::RIB_PULSE:
            startRibPulseEffect();
            return;

        case LightingEffect::RANDOM_FADE:
            startRandomFadeEffect();
            return;

        case LightingEffect::METEOR_SHOWER:
            startMeteorShowerEffect();
            return;

        case LightingEffect::COMET_RING:
            startCometRingEffect();
            return;

        case LightingEffect::DUAL_RIB_WAVE:
            startDualRibWaveEffect();
            return;
    }
}

void updateLightingEffects()
{
    if (operatingMode != OperatingMode::LIGHTING_EFFECTS ||
        machineState != MachineState::LIGHTING_EFFECTS)
    {
        return;
    }

    if (!lightingEffectRunning)
    {
        startSelectedLightingEffect();
    }

    switch (lightingEffect)
    {
        case LightingEffect::RIB_PULSE:
            updateRibPulseEffect();
            return;

        case LightingEffect::RANDOM_FADE:
            updateRandomFadeEffect();
            return;

        case LightingEffect::METEOR_SHOWER:
            updateMeteorShowerEffect();
            return;

        case LightingEffect::COMET_RING:
            updateCometRingEffect();
            return;

        case LightingEffect::DUAL_RIB_WAVE:
            updateDualRibWaveEffect();
            return;
    }
}

void enterLightingEffectsAfterShutdown()
{
    operatingMode = OperatingMode::LIGHTING_EFFECTS;
    lightingModeRequested = false;
    machineState = MachineState::LIGHTING_EFFECTS;
    autoCycleState = AutoCycleState::IDLE;

    // completeSafeShutdown() has already disabled the motor. Do not
    // re-enable it while lighting-only mode is active.
    startSelectedLightingEffect();

    Serial.println("Lighting Effects mode active");
    Serial.println("Motor remains disabled; homing will be required before motion");
}

void requestLightingEffectsMode()
{
    if (!motorInitialized)
    {
        Serial.println("Cannot enter Lighting Effects mode: motor is not initialized");
        return;
    }

    if (operatingMode == OperatingMode::LIGHTING_EFFECTS)
    {
        return;
    }

    lightingModeRequested = true;

    if (machineState == MachineState::SHUTDOWN_LOCKED)
    {
        // A previous safe shutdown already parked the mechanism and
        // disabled the motor, so no further motor movement is needed.
        enterLightingEffectsAfterShutdown();
        return;
    }

    if (machineState == MachineState::HOMING_SEEK ||
        machineState == MachineState::HOMING_BACKOFF)
    {
        // Finish homing first so the travel reference is valid, then perform
        // the normal safe shutdown. completeSafeShutdown() will enter
        // Lighting Effects mode because lightingModeRequested remains true.
        lightingModeRequested = true;
        safeShutdownAfterHoming = true;

        Serial.println("Lighting Effects requested during homing");
        Serial.println("Homing will finish before safe shutdown");
        Serial.println("Lighting Effects will start after shutdown completes");
        return;
    }

    if (machineState != MachineState::READY)
    {
        lightingModeRequested = false;
        Serial.println("Cannot enter Lighting Effects mode from the current machine state");
        return;
    }

    Serial.println("Lighting Effects mode requested");
    Serial.println("Performing safe shutdown first");
    startSafeShutdown();
}

void requestMotorMode()
{
    lightingModeRequested = false;

    if (operatingMode == OperatingMode::LIGHTING_EFFECTS)
    {
        stopLightingEffectMode();
        operatingMode = OperatingMode::MOTOR;
        machineState = MachineState::SHUTDOWN_LOCKED;
        autoCycleState = AutoCycleState::IDLE;

        Serial.println("Motor mode selected");
        Serial.println("Homing is required before motor operation");
    }
}

// ==================================================
// NTP / clocked-cycle helpers
// ==================================================

bool ntpTimeValid()
{
    return time(nullptr) >= NTP_VALID_EPOCH;
}

const char* cycleModeName()
{
    switch (cycleMode)
    {
        case CycleMode::HOUR: return "Hour";
        case CycleMode::MINUTE: return "Minute";
        case CycleMode::CONTINUOUS: return "Continuous";
    }
    return "Hour";
}

unsigned long clockCyclePeriodSeconds()
{
    return cycleMode == CycleMode::MINUTE ? 60UL : 3600UL;
}

unsigned long clockRaiseIntervalSeconds()
{
    return cycleMode == CycleMode::MINUTE ? 1UL : 60UL;
}

bool clockedCycleMode()
{
    return cycleMode == CycleMode::HOUR || cycleMode == CycleMode::MINUTE;
}

long long currentClockPeriodIndex()
{
    if (!ntpTimeValid()) return -1;
    return static_cast<long long>(time(nullptr) / clockCyclePeriodSeconds());
}

void requestCycleMode(uint8_t requestedValue)
{
    const CycleMode requested = static_cast<CycleMode>(requestedValue);
    if (requested == cycleMode)
    {
        return;
    }

    if (automaticCycleActive())
    {
        abortAutomaticCycle();
    }

    cycleMode = requested;
    automaticCycleRunning = false;
    clockCyclePeriodIndex = -1;
    clockRaiseStep = 0;

    Serial.print("Cycle mode selected: ");
    Serial.println(cycleModeName());

    // Motor-cycle mode changes take effect immediately when the mechanism
    // is homed and available. If it is shutdown/lighting-locked, homing will
    // start the selected mode automatically when home completes.
    if (operatingMode == OperatingMode::MOTOR &&
        machineState == MachineState::READY)
    {
        Serial.println("Restarting cycle in selected mode");
        startAutomaticCycle();
    }
    else
    {
        Serial.println("Selected mode will start after homing");
    }
}

// ==================================================
// Automatic cycle
// ==================================================

void setAutoRPM(float rpm)
{
    autoCurrentRPM = rpm;

    motor.velocity_limit =
        rpmToRadiansPerSecond(rpm);
}

void startNextRaiseStep()
{
    const float stepRadians =
        distanceToRadians(AUTO_RAISE_STEP_MM);

    // Negative direction raises the weight.
    targetAngle =
        clampTargetToTravel(
            motor.shaft_angle - stepRadians
        );

    setAutoRPM(AUTO_RAISE_RPM);

    autoCycleState =
        AutoCycleState::RAISING_STEP;

    Serial.print("Automatic raise step: ");
    Serial.print(AUTO_RAISE_STEP_MM);
    Serial.println(" mm");
}

void renderPreDropCue(
    uint8_t topBrightness,
    uint8_t secondBrightness,
    uint8_t thirdBrightness
)
{
    clearAllLightingChannels();

    for (uint8_t channel = 0; channel < NUM_CHANNELS; channel++)
    {
        for (uint8_t ribInChannel = 0;
             ribInChannel < RIBS_PER_CH;
             ribInChannel++)
        {
            // Established endpoint convention:
            // ribPos 0 = physical TOP, then 1 and 2 proceed downward.
            addRibLed(
                channel,
                ribInChannel,
                0,
                topBrightness
            );

            addRibLed(
                channel,
                ribInChannel,
                1,
                secondBrightness
            );

            addRibLed(
                channel,
                ribInChannel,
                2,
                thirdBrightness
            );
        }
    }

    FastLED.show();
}

void beginPreDropLighting(bool clocked)
{
    targetAngle = topAngle;
    setAutoRPM(AUTO_MIN_DECEL_RPM);

    preDropForClockedCycle = clocked;
    preDropStartedAt = millis();
    autoCycleState = AutoCycleState::PRE_DROP_LIGHTING;

    renderPreDropCue(0, 0, 0);

    Serial.println("Pre-drop top LED cue started");
}

void finishPreDropLighting()
{
    renderPreDropCue(0, 0, 0);

    autoCycleState = AutoCycleState::DESCENDING;
    setAutoRPM(AUTO_RAISE_RPM);
    targetAngle = bottomAngle;
    autoLastUpdateAt = millis();

    if (preDropForClockedCycle)
    {
        clockRaiseStep = 0;
        Serial.print(cycleModeName());
        Serial.println(" pre-drop cue complete - dropping ball");
    }
    else
    {
        Serial.println("Pre-drop cue complete");
        Serial.println("Automatic descent started");
    }
}

void updatePreDropLighting()
{
    const uint32_t elapsed = millis() - preDropStartedAt;

    if (elapsed >= PRE_DROP_TOTAL_MS)
    {
        finishPreDropLighting();
        return;
    }

    uint8_t topLevel = 0;
    uint8_t secondLevel = 0;
    uint8_t thirdLevel = 0;

    if (elapsed < PRE_DROP_BUILD_MS)
    {
        // Stage 1: top pixel builds smoothly from black to full over 2 s.
        float build =
            static_cast<float>(elapsed) /
            static_cast<float>(PRE_DROP_BUILD_MS);

        build = smoothStep(
            clampFloat(build, 0.0f, 1.0f)
        );

        topLevel =
            static_cast<uint8_t>(build * 255.0f);
    }
    else if (elapsed <
             (PRE_DROP_BUILD_MS + PRE_DROP_FIRE_MS))
    {
        // Stage 2: with the top held at full, fire downward through
        // the next two LEDs in sequence.
        topLevel = 255;

        const uint32_t fireElapsed =
            elapsed - PRE_DROP_BUILD_MS;

        if (fireElapsed < PRE_DROP_FIRE_STEP_MS)
        {
            float p =
                static_cast<float>(fireElapsed) /
                static_cast<float>(PRE_DROP_FIRE_STEP_MS);

            // Second layer peaks at 50% of the top layer.
            secondLevel =
                static_cast<uint8_t>(
                    smoothStep(p) * 64.0f
                );
        }
        else
        {
            secondLevel = 64;

            float p =
                static_cast<float>(
                    fireElapsed - PRE_DROP_FIRE_STEP_MS
                ) /
                static_cast<float>(PRE_DROP_FIRE_STEP_MS);

            // Third layer peaks at 25% of the top layer.
            thirdLevel =
                static_cast<uint8_t>(
                    smoothStep(
                        clampFloat(p, 0.0f, 1.0f)
                    ) * 32.0f
                );
        }
    }
    else
    {
        // Stage 3: all three lit pixels fade together to black over 0.5 s.
        const uint32_t fadeElapsed =
            elapsed -
            PRE_DROP_BUILD_MS -
            PRE_DROP_FIRE_MS;

        float fade =
            1.0f -
            (
                static_cast<float>(fadeElapsed) /
                static_cast<float>(PRE_DROP_FADE_OUT_MS)
            );

        fade = smoothStep(
            clampFloat(fade, 0.0f, 1.0f)
        );

        topLevel =
            static_cast<uint8_t>(fade * 255.0f);
        secondLevel =
            static_cast<uint8_t>(fade * 32.0f);
        thirdLevel =
            static_cast<uint8_t>(fade * 64.0f);
    }

    renderPreDropCue(
        topLevel,
        secondLevel,
        thirdLevel
    );
}

void startAutomaticDescent()
{
    Serial.println("Top reached");
    beginPreDropLighting(false);
}

void startAutomaticCycle()
{
    if (!readyForManualMotion())
    {
        return;
    }

    if (operatingMode != OperatingMode::MOTOR)
    {
        Serial.println("Cannot start motor cycle while Lighting Effects mode is active");
        return;
    }

    autoCycleState = AutoCycleState::IDLE;
    automaticCycleRunning = true;

    Serial.println();
    Serial.print("Automatic cycle started: ");
    Serial.println(cycleModeName());

    if (cycleMode == CycleMode::CONTINUOUS)
    {
        const float distanceAboveTop =
            radiansToDistance(topAngle - motor.shaft_angle);

        if (fabsf(distanceAboveTop) <= AUTO_RAISE_STEP_MM)
        {
            targetAngle = topAngle;
            setAutoRPM(AUTO_RAISE_RPM);
            autoCycleState = AutoCycleState::RAISING_STEP;
            return;
        }

        startNextRaiseStep();
        return;
    }

    if (!ntpTimeValid())
    {
        automaticCycleRunning = false;
        Serial.println("Cannot start clocked cycle: NTP time is not synchronized yet");
        return;
    }

    // Clocked modes join the current wall-clock phase immediately instead
    // of first moving to the top.  This lets a cycle started part-way through
    // an hour/minute display the correct current position straight away.
    const time_t now = time(nullptr);
    const unsigned long periodSeconds = clockCyclePeriodSeconds();
    const unsigned long intervalSeconds = clockRaiseIntervalSeconds();
    const unsigned long secondsIntoPeriod =
        static_cast<unsigned long>(now % periodSeconds);

    clockCyclePeriodIndex =
        static_cast<long long>(now / periodSeconds);

    int desiredStep =
        static_cast<int>(secondsIntoPeriod / intervalSeconds);
    if (desiredStep < 0) desiredStep = 0;
    if (desiredStep > 59) desiredStep = 59;

    clockRaiseStep = desiredStep;

    const float distanceFromBottomMM =
        MAX_DISTANCE_FROM_TOP_MM *
        (static_cast<float>(clockRaiseStep) / 60.0f);

    const float distanceFromTopMM =
        MAX_DISTANCE_FROM_TOP_MM - distanceFromBottomMM;

    targetAngle = clampTargetToTravel(
        topAngle + distanceToRadians(distanceFromTopMM)
    );
    setAutoRPM(AUTO_RAISE_RPM);
    autoCycleState = AutoCycleState::CLOCK_RAISING;

    Serial.print("Clocked cycle synchronized immediately to step ");
    Serial.print(clockRaiseStep);
    Serial.print("/60 (");
    Serial.print(distanceFromBottomMM, 2);
    Serial.println(" mm above bottom)");
}

void abortAutomaticCycle()
{
    if (!automaticCycleActive())
    {
        Serial.println("No automatic cycle is active");
        return;
    }

    if (!motorOutputEnabled)
    {
        stopLightingPulse();
        motor.enable();
        motorOutputEnabled = true;
        targetAngle = motor.shaft_angle;
    }

    holdCurrentPosition();
    autoCycleState = AutoCycleState::IDLE;
    automaticCycleRunning = false;
    clockCyclePeriodIndex = -1;
    clockRaiseStep = 0;

    Serial.println("Automatic cycle aborted");
    Serial.println("Motor holding current position");
}

void completeSafeShutdown()
{
    // Stop commanding torque, then disable the motor output.
    targetAngle = motor.shaft_angle;
    motor.move(targetAngle);
    motor.disable();
    motorOutputEnabled = false;

    // Invalidate the previous homed/ready state. A fresh homing operation
    // is mandatory before any cycle or manual motion can run again.
    autoCycleState = AutoCycleState::IDLE;
    automaticCycleRunning = false;
    clockCyclePeriodIndex = -1;
    clockRaiseStep = 0;
    machineState = MachineState::SHUTDOWN_LOCKED;

    // Publish the safe-shutdown state immediately instead of waiting for
    // the normal periodic MQTT update.
    publishMqttState(true);

    Serial.println("Safe shutdown complete");
    Serial.println("Ball is at bottom; motor disabled");

    if (lightingModeRequested)
    {
        enterLightingEffectsAfterShutdown();
    }
    else
    {
        Serial.println("Homing is required before the next cycle");
    }
}

void startSafeShutdown()
{
    if (!motorInitialized)
    {
        Serial.println("Cannot shut down safely: motor is not initialized");
        return;
    }

    if (machineState == MachineState::HOMING_SEEK ||
        machineState == MachineState::HOMING_BACKOFF)
    {
        safeShutdownAfterHoming = true;
        Serial.println("Safe shutdown queued until homing completes");
        return;
    }

    if (machineState != MachineState::READY)
    {
        Serial.println("Cannot shut down safely: machine must be homed and ready");
        return;
    }

    // A directly started shutdown supersedes any stale queued request.
    safeShutdownAfterHoming = false;

    // If the lighting pulse has disabled the motor, stop the animation
    // and restore motor control before beginning the descent.
    if (!motorOutputEnabled)
    {
        stopLightingPulse();
        motor.enable();
        motorOutputEnabled = true;

        // Resume control from the encoder's current position to avoid
        // a sudden jump when the driver is re-enabled.
        targetAngle = motor.shaft_angle;
    }

    const float bottomErrorMM =
        fabsf(radiansToDistance(bottomAngle - motor.shaft_angle));

    // Already at the bottom: shutdown immediately and require re-homing.
    if (bottomErrorMM <= BOTTOM_TRIGGER_TOLERANCE_MM)
    {
        targetAngle = bottomAngle;
        setAutoRPM(AUTO_MIN_DECEL_RPM);

        Serial.println();
        completeSafeShutdown();
        return;
    }

    // Cancel whatever the automatic cycle was doing and begin a
    // controlled descent to the known bottom position.
    targetAngle = bottomAngle;
    setAutoRPM(AUTO_RAISE_RPM);
    autoLastUpdateAt = millis();
    autoCycleState = AutoCycleState::SHUTDOWN_DESCENT;

    Serial.println();
    Serial.println("Safe shutdown requested");
    Serial.println("Lowering ball to bottom");
}

void updateAutoVelocity(float desiredRPM)
{
    const unsigned long now = millis();

    float elapsedSeconds =
        static_cast<float>(now - autoLastUpdateAt) /
        1000.0f;

    autoLastUpdateAt = now;

    // Avoid a large first update after a delay.
    elapsedSeconds =
        clampFloat(elapsedSeconds, 0.0f, 0.1f);

    if (desiredRPM > autoCurrentRPM)
    {
        autoCurrentRPM +=
            AUTO_ACCELERATION_RPM_PER_SEC *
            elapsedSeconds;

        if (autoCurrentRPM > desiredRPM)
        {
            autoCurrentRPM = desiredRPM;
        }
    }
    else
    {
        autoCurrentRPM -=
            AUTO_DECELERATION_RPM_PER_SEC *
            elapsedSeconds;

        if (autoCurrentRPM < desiredRPM)
        {
            autoCurrentRPM = desiredRPM;
        }
    }

    motor.velocity_limit =
        rpmToRadiansPerSecond(autoCurrentRPM);
}

void startClockedDescent()
{
    if (!automaticCycleRunning || !clockedCycleMode())
    {
        return;
    }

    Serial.print(cycleModeName());
    Serial.println(" boundary reached - starting pre-drop lighting cue");

    beginPreDropLighting(true);
}

void beginClockRaisePhase()
{
    if (!ntpTimeValid())
    {
        Serial.println("NTP lost during clocked cycle; holding at bottom");
        holdCurrentPosition();
        autoCycleState = AutoCycleState::IDLE;
        automaticCycleRunning = false;
        return;
    }

    // The drop belongs to the current wall-clock period. Raising is phase
    // locked to that period: 60 equal position increments. Step 1 is
    // commanded as soon as the bottom effect completes; subsequent targets
    // advance on each NTP minute (Hour mode) or second (Minute mode). This
    // makes step 60 occur during the final slice, leaving the ball at top
    // before the next drop boundary.
    clockCyclePeriodIndex = currentClockPeriodIndex();
    clockRaiseStep = 0;
    autoCycleState = AutoCycleState::CLOCK_RAISING;

    Serial.println("Clocked raise phase started");
}

void updateClockRaisePhase()
{
    if (!ntpTimeValid())
    {
        Serial.println("NTP time became invalid; clocked cycle aborted");
        holdCurrentPosition();
        autoCycleState = AutoCycleState::IDLE;
        automaticCycleRunning = false;
        return;
    }

    const time_t now = time(nullptr);
    const unsigned long periodSeconds = clockCyclePeriodSeconds();
    const unsigned long intervalSeconds = clockRaiseIntervalSeconds();
    const long long periodIndex = static_cast<long long>(now / periodSeconds);

    // A new hour/minute has arrived. Normally the ball is already at top.
    // If motion lagged, finish the top move first rather than dropping early.
    if (periodIndex != clockCyclePeriodIndex)
    {
        targetAngle = topAngle;
        setAutoRPM(AUTO_RAISE_RPM);

        if (angleReached(topAngle))
        {
            clockCyclePeriodIndex = periodIndex;
            startClockedDescent();
        }
        return;
    }

    const unsigned long secondsIntoPeriod =
        static_cast<unsigned long>(now % periodSeconds);

    int desiredStep =
        static_cast<int>(secondsIntoPeriod / intervalSeconds);
    if (desiredStep < 0) desiredStep = 0;
    if (desiredStep > 59) desiredStep = 59;

    if (desiredStep != clockRaiseStep)
    {
        clockRaiseStep = desiredStep;

        const float distanceFromBottomMM =
            MAX_DISTANCE_FROM_TOP_MM *
            (static_cast<float>(clockRaiseStep) / 60.0f);

        const float distanceFromTopMM =
            MAX_DISTANCE_FROM_TOP_MM - distanceFromBottomMM;

        targetAngle = clampTargetToTravel(
            topAngle + distanceToRadians(distanceFromTopMM)
        );
        setAutoRPM(AUTO_RAISE_RPM);

        Serial.print("Clock raise step ");
        Serial.print(clockRaiseStep);
        Serial.print("/60 -> ");
        Serial.print(distanceFromBottomMM, 2);
        Serial.println(" mm above bottom");
    }
}

void updateAutomaticCycle()
{
    if (machineState != MachineState::READY)
    {
        return;
    }

    switch (autoCycleState)
    {
        case AutoCycleState::IDLE:
        case AutoCycleState::COMPLETE:
            return;

        case AutoCycleState::CLOCK_POSITIONING_TOP:
        {
            if (!angleReached(topAngle))
            {
                return;
            }

            targetAngle = topAngle;
            clockCyclePeriodIndex = currentClockPeriodIndex();
            autoCycleState = AutoCycleState::CLOCK_WAITING_DROP;
            Serial.print("At top; waiting for next ");
            Serial.print(cycleModeName());
            Serial.println(" boundary");
            return;
        }

        case AutoCycleState::CLOCK_WAITING_DROP:
        {
            if (!ntpTimeValid())
            {
                Serial.println("NTP time invalid; clocked cycle aborted");
                holdCurrentPosition();
                autoCycleState = AutoCycleState::IDLE;
                automaticCycleRunning = false;
                return;
            }

            const long long periodIndex = currentClockPeriodIndex();
            if (periodIndex != clockCyclePeriodIndex)
            {
                clockCyclePeriodIndex = periodIndex;
                startClockedDescent();
            }
            return;
        }

        case AutoCycleState::CLOCK_RAISING:
        {
            updateClockRaisePhase();
            return;
        }

        case AutoCycleState::RAISING_STEP:
        {
            if (!angleReached(targetAngle))
            {
                return;
            }

            // The logical top has been reached.
            if (angleReached(topAngle))
            {
                startAutomaticDescent();
                return;
            }

            autoStepCompletedAt = millis();

            autoCycleState =
                AutoCycleState::WAITING_FOR_NEXT_STEP;

            Serial.println("Raise step complete");
            Serial.println("Waiting 10 seconds");

            return;
        }

        case AutoCycleState::WAITING_FOR_NEXT_STEP:
        {
            if ((millis() - autoStepCompletedAt) >=
                AUTO_RAISE_INTERVAL_MS)
            {
                startNextRaiseStep();
            }

            return;
        }

        case AutoCycleState::PRE_DROP_LIGHTING:
        {
            updatePreDropLighting();
            return;
        }

        case AutoCycleState::DESCENDING:
        {
            float remainingMM =
                radiansToDistance(
                    bottomAngle -
                    motor.shaft_angle
                );

            if (remainingMM < 0.0f)
            {
                remainingMM = 0.0f;
            }

            // if (angleReached(bottomAngle))
            // {
            //     targetAngle = bottomAngle;
            //     autoCurrentRPM = 0.0f;

            //     Serial.println("Bottom reached");
            //     startBottomLightingPulse();
            //     return;
            // }

            const float bottomErrorMM = fabsf(radiansToDistance(bottomAngle - motor.shaft_angle));

            if (bottomErrorMM <= BOTTOM_TRIGGER_TOLERANCE_MM)
            {
                targetAngle = bottomAngle;
                autoCurrentRPM = 0.0f;

                Serial.println("Bottom reached");
                startBottomLightingPulse();
                return;
            }

            float desiredRPM = AUTO_TOP_SPEED_RPM;

            if (remainingMM <= AUTO_DECEL_DISTANCE_MM)
            {
                const float fraction =
                    remainingMM /
                    AUTO_DECEL_DISTANCE_MM;

                const float shapedFraction =
                    smoothStep(fraction);

                desiredRPM =
                    AUTO_MIN_DECEL_RPM +
                    (
                        AUTO_TOP_SPEED_RPM -
                        AUTO_MIN_DECEL_RPM
                    ) *
                    shapedFraction;
            }

            updateAutoVelocity(desiredRPM);
            return;
        }

        case AutoCycleState::SHUTDOWN_DESCENT:
        {
            float remainingMM =
                radiansToDistance(
                    bottomAngle -
                    motor.shaft_angle
                );

            if (remainingMM < 0.0f)
            {
                remainingMM = 0.0f;
            }

            const float bottomErrorMM =
                fabsf(
                    radiansToDistance(
                        bottomAngle - motor.shaft_angle
                    )
                );

            if (bottomErrorMM <= BOTTOM_TRIGGER_TOLERANCE_MM)
            {
                targetAngle = bottomAngle;
                setAutoRPM(AUTO_MIN_DECEL_RPM);
                completeSafeShutdown();
                return;
            }

            float desiredRPM = AUTO_TOP_SPEED_RPM;

            if (remainingMM <= AUTO_DECEL_DISTANCE_MM)
            {
                const float fraction =
                    remainingMM /
                    AUTO_DECEL_DISTANCE_MM;

                desiredRPM =
                    AUTO_MIN_DECEL_RPM +
                    (
                        AUTO_TOP_SPEED_RPM -
                        AUTO_MIN_DECEL_RPM
                    ) *
                    smoothStep(fraction);
            }

            updateAutoVelocity(desiredRPM);
            return;
        }

        case AutoCycleState::LIGHTING_PULSE:
        {
            updateBottomLightingPulse();
            return;
        }
    }
}

// ==================================================
// Manual motion commands
// ==================================================

void commandRelativeRevolutions(
    float revolutions,
    float rpm
)
{
    if (!readyForManualMotion())
    {
        return;
    }

    if (revolutions == 0.0f || rpm <= 0.0f)
    {
        Serial.println("Invalid movement or RPM");
        return;
    }

    motor.velocity_limit =
        rpmToRadiansPerSecond(rpm);

    targetAngle =
        clampTargetToTravel(
            motor.shaft_angle +
            revolutionsToRadians(revolutions)
        );
}

void commandRelativeDistance(
    float distanceMM,
    float rpm
)
{
    if (!readyForManualMotion())
    {
        return;
    }

    if (distanceMM == 0.0f || rpm <= 0.0f)
    {
        Serial.println("Invalid distance or RPM");
        return;
    }

    motor.velocity_limit =
        rpmToRadiansPerSecond(rpm);

    targetAngle =
        clampTargetToTravel(
            motor.shaft_angle +
            distanceToRadians(distanceMM)
        );
}

void commandAbsoluteDistance(
    float distanceFromTopMM,
    float rpm
)
{
    if (!readyForManualMotion())
    {
        return;
    }

    if (rpm <= 0.0f)
    {
        Serial.println("RPM must be greater than zero");
        return;
    }

    distanceFromTopMM =
        clampFloat(
            distanceFromTopMM,
            0.0f,
            MAX_DISTANCE_FROM_TOP_MM
        );

    motor.velocity_limit =
        rpmToRadiansPerSecond(rpm);

    targetAngle =
        topAngle +
        distanceToRadians(distanceFromTopMM);
}

// ==================================================
// Wi-Fi and MQTT
// ==================================================

// Forward declaration: MQTT raw commands reuse the serial command parser.
void processCommand(String command, Print* reply = nullptr);

const char* machineStateName()
{
    switch (machineState)
    {
        case MachineState::STARTUP: return "STARTUP";
        case MachineState::HOMING_SEEK: return "HOMING_SEEK";
        case MachineState::HOMING_BACKOFF: return "HOMING_BACKOFF";
        case MachineState::READY: return "READY";
        case MachineState::SHUTDOWN_LOCKED: return "SHUTDOWN_LOCKED";
        case MachineState::LIGHTING_EFFECTS: return "LIGHTING_EFFECTS";
        case MachineState::LIMIT_FAULT: return "LIMIT_FAULT";
        case MachineState::HOMING_FAULT: return "HOMING_FAULT";
        case MachineState::MOTOR_FAULT: return "MOTOR_FAULT";
    }

    return "UNKNOWN";
}

const char* autoCycleStateName()
{
    switch (autoCycleState)
    {
        case AutoCycleState::IDLE: return "IDLE";
        case AutoCycleState::RAISING_STEP: return "RAISING_STEP";
        case AutoCycleState::WAITING_FOR_NEXT_STEP: return "WAITING";
        case AutoCycleState::PRE_DROP_LIGHTING: return "PRE_DROP_LIGHTING";
        case AutoCycleState::DESCENDING: return "DESCENDING";
        case AutoCycleState::CLOCK_POSITIONING_TOP: return "CLOCK_POSITIONING_TOP";
        case AutoCycleState::CLOCK_WAITING_DROP: return "CLOCK_WAITING_DROP";
        case AutoCycleState::CLOCK_RAISING: return "CLOCK_RAISING";
        case AutoCycleState::SHUTDOWN_DESCENT: return "SHUTDOWN_DESCENT";
        case AutoCycleState::LIGHTING_PULSE: return "LIGHTING_PULSE";
        case AutoCycleState::COMPLETE: return "COMPLETE";
    }

    return "UNKNOWN";
}

const char* operatingModeName()
{
    return operatingMode == OperatingMode::LIGHTING_EFFECTS
        ? "Lighting Effects"
        : "Motor";
}

const char* lightingEffectName()
{
    switch (lightingEffect)
    {
        case LightingEffect::RIB_PULSE: return "Rib Pulse";
        case LightingEffect::RANDOM_FADE: return "Random Fade";
        case LightingEffect::METEOR_SHOWER: return "Meteor Shower";
        case LightingEffect::COMET_RING: return "Comet Ring";
        case LightingEffect::DUAL_RIB_WAVE: return "Rib Wave";
    }

    return "Rib Pulse";
}

void mqttPublishDiscovery(
    const char* component,
    const char* objectId,
    const String& payload
)
{
    char topic[160];
    snprintf(
        topic,
        sizeof(topic),
        "%s/%s/%s/%s/config",
        HA_DISCOVERY_PREFIX,
        component,
        MQTT_NODE_ID,
        objectId
    );

    mqttClient.publish(topic, payload.c_str(), true);
}

String mqttDeviceJson()
{
    String json = "\"device\":{";
    json += "\"identifiers\":[\"timelight_esp32\"],";
    json += "\"name\":\"TimeLight\",";
    json += "\"manufacturer\":\"Custom\",";
    json += "\"model\":\"ESP32 Motor Lighting Controller\"}";
    return json;
}

void publishHomeAssistantDiscovery()
{
    const String availability =
        String("\"availability_topic\":\"") + MQTT_BASE_TOPIC + "/availability\",";
    const String device = mqttDeviceJson();

    mqttPublishDiscovery(
        "button",
        "home",
        String("{\"name\":\"Home\",\"unique_id\":\"timelight_home\",") +
        "\"command_topic\":\"timelight/command/home\"," +
        "\"payload_press\":\"PRESS\"," + availability + device + "}"
    );

    mqttPublishDiscovery(
        "button",
        "start_cycle",
        String("{\"name\":\"Start Cycle\",\"unique_id\":\"timelight_start_cycle\",") +
        "\"command_topic\":\"timelight/command/start_cycle\"," +
        "\"payload_press\":\"PRESS\"," + availability + device + "}"
    );

    mqttPublishDiscovery(
        "button",
        "abort",
        String("{\"name\":\"Abort\",\"unique_id\":\"timelight_abort\",") +
        "\"command_topic\":\"timelight/command/abort\"," +
        "\"payload_press\":\"PRESS\"," + availability + device + "}"
    );

    mqttPublishDiscovery(
        "button",
        "safe_shutdown",
        String("{\"name\":\"Safe Shutdown\",\"unique_id\":\"timelight_safe_shutdown\",") +
        "\"command_topic\":\"timelight/command/safe_shutdown\"," +
        "\"payload_press\":\"PRESS\"," + availability + device + "}"
    );

    mqttPublishDiscovery(
        "select",
        "operating_mode",
        String("{\"name\":\"Mode\",\"unique_id\":\"timelight_operating_mode\",") +
        "\"command_topic\":\"timelight/command/mode\"," +
        "\"state_topic\":\"timelight/state/mode\"," +
        "\"options\":[\"Motor\",\"Lighting Effects\"]," + availability + device + "}"
    );

    mqttPublishDiscovery(
        "select",
        "cycle_mode",
        String("{\"name\":\"Cycle Mode\",\"unique_id\":\"timelight_cycle_mode\",") +
        "\"command_topic\":\"timelight/command/cycle_mode\"," +
        "\"state_topic\":\"timelight/state/cycle_mode\"," +
        "\"options\":[\"Hour\",\"Minute\",\"Continuous\"]," + availability + device + "}"
    );

    mqttPublishDiscovery(
        "select",
        "lighting_effect",
        String("{\"name\":\"Lighting Effect\",\"unique_id\":\"timelight_lighting_effect\",") +
        "\"command_topic\":\"timelight/command/lighting_effect\"," +
        "\"state_topic\":\"timelight/state/lighting_effect\"," +
        "\"options\":[\"Rib Pulse\",\"Random Fade\",\"Meteor Shower\",\"Comet Ring\",\"Rib Wave\"]," + availability + device + "}"
    );

    mqttPublishDiscovery(
        "number",
        "target_position",
        String("{\"name\":\"Target Position\",\"unique_id\":\"timelight_target_position\",") +
        "\"command_topic\":\"timelight/command/position_mm\"," +
        "\"state_topic\":\"timelight/state/distance_mm\"," +
        "\"min\":0,\"max\":" + String(MAX_DISTANCE_FROM_TOP_MM, 1) +
        ",\"step\":0.5,\"unit_of_measurement\":\"mm\"," +
        "\"mode\":\"slider\"," + availability + device + "}"
    );

    mqttPublishDiscovery(
        "number",
        "manual_rpm",
        String("{\"name\":\"Manual Speed\",\"unique_id\":\"timelight_manual_rpm\",") +
        "\"command_topic\":\"timelight/command/manual_rpm\"," +
        "\"state_topic\":\"timelight/state/manual_rpm\"," +
        "\"min\":1,\"max\":100,\"step\":1,\"unit_of_measurement\":\"rpm\"," +
        "\"mode\":\"box\"," + availability + device + "}"
    );

    mqttPublishDiscovery(
        "sensor",
        "machine_state",
        String("{\"name\":\"Machine State\",\"unique_id\":\"timelight_machine_state\",") +
        "\"state_topic\":\"timelight/state/machine\"," + availability + device + "}"
    );

    mqttPublishDiscovery(
        "sensor",
        "auto_state",
        String("{\"name\":\"Automatic Cycle State\",\"unique_id\":\"timelight_auto_state\",") +
        "\"state_topic\":\"timelight/state/auto\"," + availability + device + "}"
    );

    mqttPublishDiscovery(
        "sensor",
        "ntp_time",
        String("{\"name\":\"NTP Time\",\"unique_id\":\"timelight_ntp_time\",") +
        "\"state_topic\":\"timelight/state/ntp_time\"," + availability + device + "}"
    );

    mqttPublishDiscovery(
        "binary_sensor",
        "ntp_sync",
        String("{\"name\":\"NTP Synchronized\",\"unique_id\":\"timelight_ntp_sync\",") +
        "\"state_topic\":\"timelight/state/ntp_sync\"," +
        "\"payload_on\":\"ON\",\"payload_off\":\"OFF\"," + availability + device + "}"
    );

    mqttPublishDiscovery(
        "sensor",
        "distance",
        String("{\"name\":\"Distance From Top\",\"unique_id\":\"timelight_distance\",") +
        "\"state_topic\":\"timelight/state/distance_mm\"," +
        "\"unit_of_measurement\":\"mm\",\"device_class\":\"distance\"," +
        "\"state_class\":\"measurement\"," + availability + device + "}"
    );

    mqttPublishDiscovery(
        "binary_sensor",
        "limit_switch",
        String("{\"name\":\"Top Limit Switch\",\"unique_id\":\"timelight_limit_switch\",") +
        "\"state_topic\":\"timelight/state/limit_switch\"," +
        "\"payload_on\":\"ON\",\"payload_off\":\"OFF\"," + availability + device + "}"
    );

    // This text entity preserves the complete legacy command interface over
    // MQTT (H, C, X, Q, S, M,<rev>,<rpm>, D,<mm>,<rpm>, P,<mm>,<rpm>).
    mqttPublishDiscovery(
        "text",
        "raw_command",
        String("{\"name\":\"Raw Command\",\"unique_id\":\"timelight_raw_command\",") +
        "\"command_topic\":\"timelight/command/raw\"," +
        "\"state_topic\":\"timelight/state/raw_command\"," +
        "\"max\":64," + availability + device + "}"
    );
}

void publishMqttState(bool force)
{
    if (!mqttClient.connected())
    {
        return;
    }

    const unsigned long now = millis();

    if (!force &&
        (now - lastMqttStatePublishAt) < MQTT_STATE_PUBLISH_INTERVAL_MS)
    {
        return;
    }

    lastMqttStatePublishAt = now;

    mqttClient.publish("timelight/state/machine", machineStateName(), true);
    mqttClient.publish("timelight/state/auto", autoCycleStateName(), true);
    mqttClient.publish("timelight/state/mode", operatingModeName(), true);
    mqttClient.publish("timelight/state/cycle_mode", cycleModeName(), true);
    mqttClient.publish("timelight/state/lighting_effect", lightingEffectName(), true);
    mqttClient.publish("timelight/state/ntp_sync", ntpTimeValid() ? "ON" : "OFF", true);

    if (ntpTimeValid())
    {
        time_t nowEpoch = time(nullptr);
        struct tm timeInfo;
        char timeBuffer[32];
        localtime_r(&nowEpoch, &timeInfo);
        strftime(timeBuffer, sizeof(timeBuffer), "%Y-%m-%d %H:%M:%S", &timeInfo);
        mqttClient.publish("timelight/state/ntp_time", timeBuffer, true);
    }
    else
    {
        mqttClient.publish("timelight/state/ntp_time", "unsynchronized", true);
    }
    mqttClient.publish(
        "timelight/state/limit_switch",
        limitSwitchActive() ? "ON" : "OFF",
        true
    );

    char value[32];
    snprintf(value, sizeof(value), "%.1f", mqttManualRPM);
    mqttClient.publish("timelight/state/manual_rpm", value, true);

    if (motorInitialized && machineState == MachineState::READY)
    {
        const float distanceFromTop = clampFloat(
            radiansToDistance(motor.shaft_angle - topAngle),
            0.0f,
            MAX_DISTANCE_FROM_TOP_MM
        );

        snprintf(value, sizeof(value), "%.2f", distanceFromTop);
        mqttClient.publish("timelight/state/distance_mm", value, true);
    }
    else
    {
        mqttClient.publish("timelight/state/distance_mm", "unknown", true);
    }
}

void mqttCallback(char* topic, byte* payload, unsigned int length)
{
    String message;
    message.reserve(length + 1);

    for (unsigned int i = 0; i < length; i++)
    {
        message += static_cast<char>(payload[i]);
    }

    message.trim();
    const String topicText(topic);

    if (topicText == "timelight/command/home")
    {
        startHoming();
    }
    else if (topicText == "timelight/command/start_cycle")
    {
        startAutomaticCycle();
    }
    else if (topicText == "timelight/command/abort")
    {
        abortAutomaticCycle();
    }
    else if (topicText == "timelight/command/safe_shutdown")
    {
        startSafeShutdown();
    }
    else if (topicText == "timelight/command/mode")
    {
        if (message.equalsIgnoreCase("Lighting Effects"))
        {
            requestLightingEffectsMode();
        }
        else if (message.equalsIgnoreCase("Motor"))
        {
            requestMotorMode();
        }
    }
    else if (topicText == "timelight/command/cycle_mode")
    {
        if (message.equalsIgnoreCase("Hour"))
        {
            requestCycleMode(static_cast<uint8_t>(CycleMode::HOUR));
        }
        else if (message.equalsIgnoreCase("Minute"))
        {
            requestCycleMode(static_cast<uint8_t>(CycleMode::MINUTE));
        }
        else if (message.equalsIgnoreCase("Continuous"))
        {
            requestCycleMode(static_cast<uint8_t>(CycleMode::CONTINUOUS));
        }
    }
    else if (topicText == "timelight/command/lighting_effect")
    {
        bool effectChanged = false;

        if (message.equalsIgnoreCase("Rib Pulse"))
        {
            lightingEffect = LightingEffect::RIB_PULSE;
            effectChanged = true;
        }
        else if (message.equalsIgnoreCase("Random Fade"))
        {
            lightingEffect = LightingEffect::RANDOM_FADE;
            effectChanged = true;
        }
        else if (message.equalsIgnoreCase("Meteor Shower"))
        {
            lightingEffect = LightingEffect::METEOR_SHOWER;
            effectChanged = true;
        }
        else if (message.equalsIgnoreCase("Comet Ring"))
        {
            lightingEffect = LightingEffect::COMET_RING;
            effectChanged = true;
        }
        else if (message.equalsIgnoreCase("Rib Wave"))
        {
            lightingEffect = LightingEffect::DUAL_RIB_WAVE;
            effectChanged = true;
        }

        if (effectChanged &&
            operatingMode == OperatingMode::LIGHTING_EFFECTS &&
            machineState == MachineState::LIGHTING_EFFECTS)
        {
            stopLightingEffectMode();
            startSelectedLightingEffect();
        }
    }
    else if (topicText == "timelight/command/manual_rpm")
    {
        const float requestedRPM = message.toFloat();

        if (requestedRPM >= 1.0f && requestedRPM <= 100.0f)
        {
            mqttManualRPM = requestedRPM;
        }
    }
    else if (topicText == "timelight/command/position_mm")
    {
        const float requestedPosition = message.toFloat();
        commandAbsoluteDistance(requestedPosition, mqttManualRPM);
    }
    else if (topicText == "timelight/command/raw")
    {
        processCommand(message);
        mqttClient.publish("timelight/state/raw_command", message.c_str(), true);
    }

    publishMqttState(true);
}

void subscribeMqttCommands()
{
    mqttClient.subscribe("timelight/command/home");
    mqttClient.subscribe("timelight/command/start_cycle");
    mqttClient.subscribe("timelight/command/abort");
    mqttClient.subscribe("timelight/command/safe_shutdown");
    mqttClient.subscribe("timelight/command/mode");
    mqttClient.subscribe("timelight/command/cycle_mode");
    mqttClient.subscribe("timelight/command/lighting_effect");
    mqttClient.subscribe("timelight/command/manual_rpm");
    mqttClient.subscribe("timelight/command/position_mm");
    mqttClient.subscribe("timelight/command/raw");
}

void startWifiConnection()
{
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.persistent(false);
    WiFi.setHostname(hostname);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    lastWifiReconnectAttempt = millis();

    // UTC is sufficient for exact hour/minute boundaries. The displayed
    // timestamp below uses the ESP32 local timezone if one is configured.
    configTime(0, 0, NTP_SERVER_1, NTP_SERVER_2);

    mqttClient.setServer(MQTT_HOST, MQTT_PORT);
    mqttClient.setCallback(mqttCallback);
    mqttClient.setBufferSize(1024);
    mqttClient.setSocketTimeout(1);

    if (ENABLE_SERIAL)
    {
        Serial.print("Connecting to Wi-Fi: ");
        Serial.println(WIFI_SSID);
    }
}

void updateWifiConnection()
{
    if (WiFi.status() == WL_CONNECTED)
    {
        return;
    }

    const unsigned long now = millis();

    if ((now - lastWifiReconnectAttempt) >= WIFI_RECONNECT_INTERVAL_MS)
    {
        lastWifiReconnectAttempt = now;
        WiFi.disconnect();
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    }
}

void updateMqttConnection()
{
    if (WiFi.status() != WL_CONNECTED)
    {
        return;
    }

    if (mqttClient.connected())
    {
        mqttClient.loop();
        publishMqttState();
        return;
    }

    const unsigned long now = millis();

    if ((now - lastMqttReconnectAttempt) < MQTT_RECONNECT_INTERVAL_MS)
    {
        return;
    }

    lastMqttReconnectAttempt = now;

    bool connected = false;

    if (strlen(MQTT_USERNAME) > 0)
    {
        connected = mqttClient.connect(
            MQTT_CLIENT_ID,
            MQTT_USERNAME,
            MQTT_PASSWORD,
            "timelight/availability",
            0,
            true,
            "offline"
        );
    }
    else
    {
        connected = mqttClient.connect(
            MQTT_CLIENT_ID,
            "timelight/availability",
            0,
            true,
            "offline"
        );
    }

    if (!connected)
    {
        if (ENABLE_SERIAL)
        {
            Serial.print("MQTT connect failed, state=");
            Serial.println(mqttClient.state());
        }
        return;
    }

    if (ENABLE_SERIAL)
    {
        Serial.print("MQTT connected to ");
        Serial.print(MQTT_HOST);
        Serial.print(":");
        Serial.println(MQTT_PORT);
    }

    mqttClient.publish("timelight/availability", "online", true);
    subscribeMqttCommands();
    publishHomeAssistantDiscovery();
    publishMqttState(true);
}

// ==================================================
// Serial parser
// ==================================================

bool parseTwoFloatArguments(
    const String& command,
    float& firstValue,
    float& secondValue
)
{
    const int firstComma = command.indexOf(',');

    const int secondComma =
        command.indexOf(',', firstComma + 1);

    if (firstComma < 0 || secondComma < 0)
    {
        return false;
    }

    const String firstText =
        command.substring(
            firstComma + 1,
            secondComma
        );

    const String secondText =
        command.substring(secondComma + 1);

    if (firstText.length() == 0 ||
        secondText.length() == 0)
    {
        return false;
    }

    firstValue = firstText.toFloat();
    secondValue = secondText.toFloat();

    return true;
}

void printStatus()
{
    Serial.print("Limit switch: ");

    Serial.println(
        limitSwitchActive()
            ? "ACTIVE"
            : "released"
    );

    if (machineState == MachineState::READY)
    {
        const float distanceFromTop =
            radiansToDistance(
                motor.shaft_angle - topAngle
            );

        Serial.print("Distance from top: ");
        Serial.print(distanceFromTop, 2);
        Serial.println(" mm");
    }

    Serial.print("Cycle mode: ");
    Serial.println(cycleModeName());
    Serial.print("NTP synchronized: ");
    Serial.println(ntpTimeValid() ? "yes" : "no");

    Serial.print("Automatic cycle: ");

    switch (autoCycleState)
    {
        case AutoCycleState::IDLE:
            Serial.println("IDLE");
            break;

        case AutoCycleState::RAISING_STEP:
            Serial.println("RAISING_STEP");
            break;

        case AutoCycleState::WAITING_FOR_NEXT_STEP:
            Serial.println("WAITING");
            break;

        case AutoCycleState::DESCENDING:
            Serial.println("DESCENDING");
            break;

        case AutoCycleState::CLOCK_POSITIONING_TOP:
            Serial.println("CLOCK_POSITIONING_TOP");
            break;

        case AutoCycleState::CLOCK_WAITING_DROP:
            Serial.println("CLOCK_WAITING_DROP");
            break;

        case AutoCycleState::CLOCK_RAISING:
            Serial.println("CLOCK_RAISING");
            break;

        case AutoCycleState::SHUTDOWN_DESCENT:
            Serial.println("SHUTDOWN_DESCENT");
            break;

        case AutoCycleState::LIGHTING_PULSE:
            Serial.println("LIGHTING_PULSE");
            break;

        case AutoCycleState::COMPLETE:
            Serial.println("COMPLETE");
            break;
    }
}

void processCommand(String command, Print* reply)
{
    command.trim();
    command.toUpperCase();

    if (command.length() == 0)
    {
        return;
    }

    if (reply != nullptr)
    {
        reply->print("> ");
        reply->println(command);
    }

    if (command == "H")
    {
        startHoming();
        if (reply != nullptr) reply->println("Homing requested");
        return;
    }

    if (command == "C")
    {
        startAutomaticCycle();
        if (reply != nullptr) reply->println("Automatic cycle requested");
        return;
    }

    if (command == "X")
    {
        abortAutomaticCycle();
        if (reply != nullptr) reply->println("Abort requested");
        return;
    }

    if (command == "Q")
    {
        startSafeShutdown();
        if (reply != nullptr) reply->println("Safe shutdown requested");
        return;
    }

    if (command == "S")
    {
        printStatus();

        if (reply != nullptr)
        {
            reply->print("Limit switch: ");
            reply->println(limitSwitchActive() ? "ACTIVE" : "released");

            if (machineState == MachineState::READY)
            {
                const float distanceFromTop = radiansToDistance(motor.shaft_angle - topAngle);
                reply->print("Distance from top: ");
                reply->print(distanceFromTop, 2);
                reply->println(" mm");
            }

            reply->print("Wi-Fi IP: ");
            reply->println(WiFi.localIP());
        }
        return;
    }

    if (command == "CM,HOUR")
    {
        requestCycleMode(static_cast<uint8_t>(CycleMode::HOUR));
        return;
    }
    if (command == "CM,MINUTE")
    {
        requestCycleMode(static_cast<uint8_t>(CycleMode::MINUTE));
        return;
    }
    if (command == "CM,CONTINUOUS")
    {
        requestCycleMode(static_cast<uint8_t>(CycleMode::CONTINUOUS));
        return;
    }

    float value = 0.0f;
    float rpm = 0.0f;

    if (command.startsWith("M,"))
    {
        if (parseTwoFloatArguments(command, value, rpm))
        {
            commandRelativeRevolutions(value, rpm);
        }
        else
        {
            Serial.println("Use: M,<revolutions>,<rpm>");
        }

        return;
    }

    if (command.startsWith("D,"))
    {
        if (parseTwoFloatArguments(command, value, rpm))
        {
            commandRelativeDistance(value, rpm);
        }
        else
        {
            Serial.println("Use: D,<distance-mm>,<rpm>");
        }

        return;
    }

    if (command.startsWith("P,"))
    {
        if (parseTwoFloatArguments(command, value, rpm))
        {
            commandAbsoluteDistance(value, rpm);
        }
        else
        {
            Serial.println(
                "Use: P,<distance-from-top-mm>,<rpm>"
            );
        }

        return;
    }

    Serial.println("Commands:");
    Serial.println("  H - home machine");
    Serial.println("  C - run automatic cycle");
    Serial.println("  X - abort automatic cycle and hold current position");
    Serial.println("  Q - safe shutdown: lower to bottom, stop cycle");
    Serial.println("  S - show status");
    Serial.println("  CM,HOUR | CM,MINUTE | CM,CONTINUOUS");
    Serial.println("  M,<revolutions>,<rpm>");
    Serial.println("  D,<distance-mm>,<rpm>");
    Serial.println("  P,<distance-from-top-mm>,<rpm>");
}

void processSerial()
{
    if (!ENABLE_SERIAL || !Serial.available())
    {
        return;
    }

    String command = Serial.readStringUntil('\n');
    processCommand(command, &Serial);
}

// ==================================================
// Setup
// ==================================================

void setup()
{
    if (ENABLE_SERIAL)
    {
        Serial.begin(SERIAL_BAUD);
        Serial.setTimeout(20);
    }

    // Wi-Fi connects asynchronously; do not wait for it before starting
    // motor/lighting initialization.
    startWifiConnection();

    setupLighting();

    pinMode(LIMIT_SWITCH_PIN, INPUT_PULLUP);

    lastRawSwitchState =
        digitalRead(LIMIT_SWITCH_PIN);

    stableSwitchState = lastRawSwitchState;
    switchChangedAt = millis();

    encoder.init();
    encoder.enableInterrupts(doA, doB);
    motor.linkSensor(&encoder);

    driver.voltage_power_supply = 12.0f;

    if (!driver.init())
    {
        Serial.println("Driver init failed");
        machineState = MachineState::MOTOR_FAULT;
        return;
    }

    motor.linkDriver(&driver);

    current_sense.linkDriver(&driver);

    if (!current_sense.init())
    {
        Serial.println("Current sense init failed");
        machineState = MachineState::MOTOR_FAULT;
        return;
    }

    //current_sense.gain_b *= -1.0f;
    motor.linkCurrentSense(&current_sense);

    motor.voltage_sensor_align = 3.0f;

    motor.torque_controller = TorqueControlType::voltage;

    motor.controller =
        MotionControlType::angle;

    motor.current_limit = 1.0f;
    motor.voltage_limit = 4.0f;
    motor.velocity_limit = 40.0f;

    motor.P_angle.P = 20.0f;
    motor.P_angle.output_ramp = 100.0f;

    motor.PID_velocity.P = 0.5f;
    motor.PID_velocity.I = 10.0f;
    motor.PID_velocity.D = 0.0f;

    motor.PID_current_q.P = 1.0f;
    motor.PID_current_q.I = 0.2f;

    motor.PID_current_d.P = 1.0f;
    motor.PID_current_d.I = 0.2f;

    motor.LPF_current_q.Tf = 0.001f;
    motor.LPF_current_d.Tf = 0.001f;

    motor.LPF_velocity.Tf = 0.02f;

    if (!motor.init())
    {
        Serial.println("Motor init failed");
        machineState = MachineState::MOTOR_FAULT;
        return;
    }

    if (!motor.initFOC())
    {
        Serial.println("FOC init failed");
        machineState = MachineState::MOTOR_FAULT;
        return;
    }

    motorInitialized = true;
    targetAngle = motor.shaft_angle;

    Serial.println("Motor initialized");
    Serial.println("Automatic homing starting");

    startHoming();
}

// ==================================================
// Main loop
// ==================================================

void loop()
{
    updateWifiConnection();
    updateMqttConnection();

    if (!motorInitialized)
    {
        processSerial();
        updateLimitSwitchLog();
        return;
    }

    // Once safe shutdown has completed into Lighting Effects mode, the
    // motor-control loop must stay completely inactive.  Gate FOC on the
    // explicit lighting-only state as well as motorOutputEnabled so an
    // accidental enable flag cannot restart torque production.
    const bool focAllowed =
        motorOutputEnabled &&
        !(operatingMode == OperatingMode::LIGHTING_EFFECTS &&
          machineState == MachineState::LIGHTING_EFFECTS);

    if (focAllowed)
    {
        motor.loopFOC();
    }
    else
    {
        // Keep shaft_angle observable without running the FOC algorithm.
        encoder.update();
    }

    // Check the raw limit before issuing another move.
    checkNormalLimitSafety();

    updateHoming();

    if (operatingMode == OperatingMode::LIGHTING_EFFECTS &&
        machineState == MachineState::LIGHTING_EFFECTS)
    {
        // Completed Lighting Effects mode owns leds[][] / FastLED.show().
        updateLightingEffects();
    }
    else
    {
        updateAutomaticCycle();
    }

    if (focAllowed)
    {
        motor.move(targetAngle);
    }

    updateLimitSwitchLog();
    processSerial();
}