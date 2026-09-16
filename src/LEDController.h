#ifndef LED_CONTROLLER_H
#define LED_CONTROLLER_H

#include <Arduino.h>

// Define PWM properties
#define PWM_FREQ 19000                                              // PWM frequency in Hz
#define PWM_RESOLUTION 11                                           // PWM resolution in bits
#define MAX_DUTY_CYCLE (( 1 << PWM_RESOLUTION ) - 1)                // Maximum duty cycle
#define MAX_BRIGHTNESS 100                                          // Logical brightness percentage
#define BRIGHTNESS_CURVE_DIVISOR 4.6416f                            // Makes 100% input approximately 100% duty
#define TEMP_MIN 2800                                               // Minimum color temperature (2800K)
#define TEMP_MAX 6000                                               // Maximum color temperature (6000K)
#define FADE_DURATION_MS 400                                        // Fade duration for brightness/temp transitions


class LEDController {
private:
    int pwmP1_W;
    int pwmP1_C;
    int pwmP2_W;
    int pwmP2_C;
    float currentBrightness;  // Brightness as a logical percentage (0-100)
    int currentTempK;         // Current color temperature (3000-6000)
    float startBrightness;
    int startTempK;
    float targetBrightness;
    int targetTempK;
    unsigned long fadeStartMs;
    bool fadeActive;

    // Set PWM values based on current brightness and temperature
    void setPWM();

    void beginFade( float newBrightness, int newTempK );

public:
    LEDController( int pin_W, int pin_C );

    // Set brightness and color temperature
    void setBrightnessAndColor( float brightness, int tempK );

    // Set brightness and color immediately, bypassing the normal fade.  This is
    // used by the HomeKit Identify sequence so its flashes remain distinct.
    void setImmediateBrightnessAndColor( float brightness, int tempK );

    // Change the brightness
    void setBrightness( float brightness );

    // Change the color temperature
    void setColorTemperature( int tempK );

    // Update fade state (non-blocking)
    void updateFade();

    // Get the current brightness and color temperature
    float getCurrentBrightness() const;

    int getCurrentColorTemperature() const;
};

#endif
