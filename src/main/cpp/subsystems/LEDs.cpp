#include "subsystems/LEDs.h"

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
        m_ledBuffer[i].SetRGB(r, g, b);
    }
    m_led.SetData(m_ledBuffer);
}
void LEDsSubsystem::FadeColor(std::array<frc::AddressableLED::LEDData, LEDConstants::kNumLEDs> inputLED, int r, int g, int b, float duration){
    float redInterval = (inputLED[0].r-r)/duration;
    float greenInterval = (inputLED[0].r-b)/duration;
    float blueInterval = (inputLED[0].r-b)/duration;
    for (int t = 0; t < duration*50; t++){ // Multiplied by 50Hz since the code runs that fast. Makes sure duration is in seconds rather than arbitrary time
        for (int ledID = 0; ledID<LEDConstants::kNumLEDs; ledID++){
            inputLED[ledID].SetRGB(
                round(inputLED[ledID].r+redInterval),   // Take existing red channel and increase it by one
                round(inputLED[ledID].g+greenInterval), // Same as above but green
                round(inputLED[ledID].b+blueInterval)   // You get the idea
            );
        }
    }
}

