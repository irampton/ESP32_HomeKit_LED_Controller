#include <Arduino.h>
#include <HomeSpan.h>
#include <driver/gpio.h>

#include "LEDController.h"

namespace {

constexpr gpio_num_t PWM_PIN_W = GPIO_NUM_4;
constexpr gpio_num_t PWM_PIN_C = GPIO_NUM_5;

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


    Light( LEDController *controller ) : Service::LightBulb(), ledController( controller ) {
        on = new Characteristic::On();
        level = new Characteristic::Brightness( 0 );
        temp = new Characteristic::ColorTemperature( 200 );
    }

    boolean update() {
        if( on->getNewVal()) {
            ledController->setBrightnessAndColor( level->getNewVal(), 3000 + ( temp->getNewVal() - 140 ) * ( 6000 - 3000 ) / ( 500 - 140 ));
        } else {
            ledController->setBrightness( 0.0 );
        }

        return ( true );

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

    homeSpan.begin( Category::Lighting, "Light 6" );

    new SpanAccessory();
    new Service::AccessoryInformation();
    new Characteristic::Identify();
    new Characteristic::Manufacturer( "Aqanta" );
    new Characteristic::SerialNumber( "AQ05A" );
    new Characteristic::Model( "Test Light Controller" );
    new Characteristic::FirmwareRevision( "1.0.0" );
    new Light( ledController );
}

void loop() {
    homeSpan.poll();
    if( ledController != nullptr ) {
        ledController->updateFade();
    }
}
