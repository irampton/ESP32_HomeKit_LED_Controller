#include <Arduino.h>
#include <driver/gpio.h>

#include "AdaptiveLighting.h"
#include "LEDController.h"

namespace {

constexpr char DEVICE_NAME[] = "Aqanta Light";

// The installed fixture's channel orientation is the inverse of the original
// W/C labels.  Keeping these assignments preserves its observed HomeKit
// warm/cool direction while using the standard mired-to-Kelvin conversion.
constexpr gpio_num_t PWM_PIN_C = GPIO_NUM_4;
constexpr gpio_num_t PWM_PIN_W = GPIO_NUM_5;

constexpr uint32_t COLOR_TEMP_MIN_MIRED = ( 1000000 + TEMP_MAX - 1 ) / TEMP_MAX;
constexpr uint32_t COLOR_TEMP_MAX_MIRED = 1000000 / TEMP_MIN;

// Keep the LED drivers disabled until LEDC takes ownership of these pins.  Set
// the output latch first so enabling output mode cannot produce a high glitch.
void forceLedPinsOff() {
    gpio_set_level( PWM_PIN_W, 0 );
    gpio_set_level( PWM_PIN_C, 0 );
    gpio_set_direction( PWM_PIN_W, GPIO_MODE_OUTPUT );
    gpio_set_direction( PWM_PIN_C, GPIO_MODE_OUTPUT );
}

// Global constructors run before Arduino's app_main()/setup(), making this the
// earliest application-level opportunity to turn the LED outputs off.
__attribute__((constructor( 101 ))) void forceLedPinsOffAtStartup() {
    forceLedPinsOff();
}

}    // namespace

// Arduino calls this at the end of its core initialization, before setup().
// Reassert the safe state in case core startup changed either pin.
void initVariant() {
    forceLedPinsOff();
}

struct Light : Service::LightBulb {

    LEDController *ledController;
    SpanCharacteristic *on;
    SpanCharacteristic *level;
    SpanCharacteristic *temp;
    AdaptiveLightingController *adaptiveLighting;


    Light( LEDController *controller ) : Service::LightBulb(), ledController( controller ) {
        on = new Characteristic::On();
        level = new Characteristic::Brightness( 0 );
        temp = new Characteristic::ColorTemperature( 200 );
        temp->setRange( COLOR_TEMP_MIN_MIRED, COLOR_TEMP_MAX_MIRED, 1 );
        new Characteristic::ConfiguredName( DEVICE_NAME );
        adaptiveLighting = new AdaptiveLightingController( level, temp, ledController );
    }

    boolean update() {
        if( adaptiveLighting->transitionControlCharacteristic()->updated()) {
            return adaptiveLighting->handleTransitionControlWrite();
        }

        if( temp->updated()) {
            adaptiveLighting->disable();
        } else if( level->updated()) {
            adaptiveLighting->brightnessChanged();
        }

        if( on->getNewVal()) {
            ledController->setBrightnessAndColor( level->getNewVal(), 1000000 / temp->getNewVal());
        } else {
            ledController->setBrightness( 0.0 );
        }

        return ( true );

    }

    void loop() override {
        adaptiveLighting->loop();
    }

};

struct IdentifyLight : Service::AccessoryInformation {
    LEDController *ledController;
    float savedBrightness = 0;
    int savedTemperature = TEMP_MIN;
    uint32_t nextChangeMs = 0;
    uint8_t step = 0;
    bool identifying = false;

    IdentifyLight( LEDController *controller )
        : Service::AccessoryInformation(), ledController( controller ) {
        new Characteristic::Identify();
        new Characteristic::Name( DEVICE_NAME );
        new Characteristic::Manufacturer( "Aqanta" );
        new Characteristic::SerialNumber( "AQ05A" );
        new Characteristic::Model( "Test Light Controller" );
        new Characteristic::FirmwareRevision( "1.0.0" );
    }

    boolean update() override {
        savedBrightness = ledController->getCurrentBrightness();
        savedTemperature = ledController->getCurrentColorTemperature();
        ledController->setImmediateBrightnessAndColor( 0, savedTemperature );
        step = 0;
        nextChangeMs = millis();
        identifying = true;
        return true;
    }

    void loop() override {
        if( !identifying || static_cast<int32_t>( millis() - nextChangeMs ) < 0 ) {
            return;
        }

        if( step >= 6 ) {
            ledController->setImmediateBrightnessAndColor( savedBrightness, savedTemperature );
            identifying = false;
            return;
        }

        const bool illuminated = ( step % 2 ) == 0;
        ledController->setImmediateBrightnessAndColor( illuminated ? 30 : 0, savedTemperature );
        nextChangeMs = millis() + 400;
        ++step;
    }
};

static LEDController *ledController;

void setup() {
    // Do this before Serial, HomeSpan, Wi-Fi, allocation, or any logging.
    forceLedPinsOff();
    ledController = new LEDController( PWM_PIN_W, PWM_PIN_C );

    Serial.begin( 115200 );

    homeSpan.setLogLevel( 2 );
    homeSpan.setWifiCredentials( "IoT", "KeepIOTOut" );

    homeSpan.begin( Category::Lighting, DEVICE_NAME );

    new SpanAccessory();
    new IdentifyLight( ledController );
    new Light( ledController );
}

void loop() {
    homeSpan.poll();
    if( ledController != nullptr ) {
        ledController->updateFade();
    }
}
