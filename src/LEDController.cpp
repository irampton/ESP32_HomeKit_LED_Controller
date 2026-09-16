#include "LEDController.h"

// Constructor to initialize PWM pins
LEDController::LEDController( int pin_W, int pin_C ) {
    pwmP1_W = pin_W;
    pwmP1_C = pin_C;

    // Initialize PWM pins
    ledcSetClockSource(LEDC_USE_APB_CLK);
    ledcAttach( pwmP1_W, PWM_FREQ, PWM_RESOLUTION );
    ledcAttach( pwmP1_C, PWM_FREQ, PWM_RESOLUTION );

    ledcWrite( pwmP1_W, 0 );
    ledcWrite( pwmP1_C, 0 );

    // Default to the lowest brightness and color temp (3000K)
    currentBrightness = 0;
    currentTempK = TEMP_MIN;
    startBrightness = currentBrightness;
    startTempK = currentTempK;
    targetBrightness = currentBrightness;
    targetTempK = currentTempK;
    fadeStartMs = 0;
    fadeActive = false;
}

void LEDController::setPWM() {
    // Clamp the temperature between 3000K and 6000K
    currentTempK = constrain( currentTempK, TEMP_MIN, TEMP_MAX );
    // Clamp the logical brightness between 0 and 100%
    currentBrightness = constrain( currentBrightness, 0, MAX_BRIGHTNESS );

    // Calculate the ratio of _W (3000K) and _C (6000K) LEDs based on the temperature
    float tempRatio = (float) ( currentTempK - TEMP_MIN ) / ( TEMP_MAX - TEMP_MIN );

    float ratio_W = 1.0f - tempRatio;    // 3000K
    float ratio_C = tempRatio;           // 6000K

    auto pwmForChannel = []( float brightness, float channelRatio ) {
        if( brightness <= 0 || channelRatio <= 0.0f ) {
            return 0;
        }

        // First calculate this channel's brightness after applying the color balance.
        float channelPercent = brightness * channelRatio;

        // Apply the output curve: 1% -> ~0.1%, 10% -> ~3.16%, 100% -> ~100% duty.
        float curvedDutyPercent = powf( channelPercent / BRIGHTNESS_CURVE_DIVISOR, 1.5f );
        int pwm = (int) ((( curvedDutyPercent / 100.0f ) * MAX_DUTY_CYCLE ) + 0.5f );

        return constrain( pwm, 0, MAX_DUTY_CYCLE );
    };

    int pwm_W = pwmForChannel( currentBrightness, ratio_W );
    int pwm_C = pwmForChannel( currentBrightness, ratio_C );

    // Write the PWM values to the respective pins
    ledcWrite( pwmP1_W, pwm_W );
    ledcWrite( pwmP1_C, pwm_C );
}

void LEDController::setBrightnessAndColor( float brightness, int tempK ) {
    float targetBrightness = constrain( brightness * MAX_BRIGHTNESS / 100.0f, 0.0f, (float) MAX_BRIGHTNESS );
    beginFade( targetBrightness, tempK );
}

void LEDController::setImmediateBrightnessAndColor( float brightness, int tempK ) {
    currentBrightness = constrain( brightness, 0.0f, (float) MAX_BRIGHTNESS );
    currentTempK = constrain( tempK, TEMP_MIN, TEMP_MAX );
    startBrightness = currentBrightness;
    startTempK = currentTempK;
    targetBrightness = currentBrightness;
    targetTempK = currentTempK;
    fadeActive = false;
    setPWM();
}

void LEDController::setBrightness( float brightness ) {
    float targetBrightness = constrain( brightness * MAX_BRIGHTNESS / 100.0f, 0.0f, (float) MAX_BRIGHTNESS );
    beginFade( targetBrightness, targetTempK );
}

void LEDController::setColorTemperature( int tempK ) {
    beginFade( targetBrightness, tempK );
}

void LEDController::beginFade( float newBrightness, int newTempK ) {
    newBrightness = constrain( newBrightness, 0.0f, (float) MAX_BRIGHTNESS );
    newTempK = constrain( newTempK, TEMP_MIN, TEMP_MAX );

    updateFade();    // Ensure we start from the latest state

    startBrightness = currentBrightness;
    startTempK = currentTempK;
    targetBrightness = newBrightness;
    targetTempK = newTempK;

    if(( startBrightness == targetBrightness ) && ( startTempK == targetTempK )) {
        fadeActive = false;
        currentBrightness = targetBrightness;
        currentTempK = targetTempK;
        setPWM();
        return;
    }

    fadeStartMs = millis();
    fadeActive = true;
    updateFade();
}

void LEDController::updateFade() {
    if( !fadeActive ) {
        return;
    }

    if( FADE_DURATION_MS <= 0 ) {
        currentBrightness = targetBrightness;
        currentTempK = targetTempK;
        fadeActive = false;
        setPWM();
        return;
    }

    unsigned long elapsed = millis() - fadeStartMs;
    float progress = min( 1.0f, (float) elapsed / FADE_DURATION_MS );

    currentBrightness = startBrightness + ( targetBrightness - startBrightness ) * progress;
    currentTempK = startTempK + ( targetTempK - startTempK ) * progress;

    setPWM();

    if( progress >= 1.0f ) {
        currentBrightness = targetBrightness;
        currentTempK = targetTempK;
        fadeActive = false;
    }
}

float LEDController::getCurrentBrightness() const {
    return currentBrightness;
}

int LEDController::getCurrentColorTemperature() const {
    return currentTempK;
}
