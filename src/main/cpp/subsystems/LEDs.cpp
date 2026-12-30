#include "subsystems/LEDs.h"
#include <frc/smartdashboard/SmartDashboard.h>

LEDsSubsystem::LEDsSubsystem() {
    m_led.SetLength(LEDConstants::kNumLEDs);
    m_led.SetData(m_ledBuffer);
    m_led.Start();
}

void LEDsSubsystem::Periodic() {
    // This method will be called once per scheduler run
}

void LEDsSubsystem::SetColor(int r, int g, int b){
    for (int i = 0; i < LEDConstants::kNumLEDs; i++) {
        m_ledBuffer[i].SetRGB(r, g, b); // Sets each of the LEDs in the buffer to the specified RGB color
    }
    m_led.SetData(m_ledBuffer);
}
void LEDsSubsystem::FadeColor(std::array<frc::AddressableLED::LEDData, LEDConstants::kNumLEDs> inputLED, int r, int g, int b, float duration){
    float redInterval = (inputLED[0].r-r)/(duration*50);    // It will be a float since we want to be able to fade over a duration of time, which will likely not be a whole number. This is the amount that the red channel will change per iteration of the loop below. Divided by duration*50 since the code runs at 50Hz and we want the iterations in the code's 50Hz, not the durations 1Hz
    float greenInterval = (inputLED[0].g-g)/(duration*50);  // This calculation is basically just slope of a linear line.
    float blueInterval = (inputLED[0].b-b)/(duration*50);
    for (int t = 0; t < duration*50; t++){ // Multiplied by 50Hz since the code runs that fast. Makes sure duration is in seconds rather than arbitrary time
        for (int ledID = 0; ledID<LEDConstants::kNumLEDs; ledID++){
            inputLED[ledID].SetRGB(
                round(inputLED[ledID].r+redInterval),   // Take existing red channel and increase it by one interval. Round to nearest int since you can only have whole numbers for RGB values
                round(inputLED[ledID].g+greenInterval), // Same as above but green
                round(inputLED[ledID].b+blueInterval)   // You get the idea
            );
        }
    }
}

