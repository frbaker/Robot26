#pragma once 

#include <frc/AddressableLED.h>
#include <frc/Timer.h>
#include <frc2/command/SubsystemBase.h>
#include "Constants.h"

class LEDsSubsystem : public frc2::SubsystemBase {
    public:
        LEDsSubsystem();
        void Periodic() override;
        void SetColor(int r, int g, int b);
        void FadeColor(std::array<frc::AddressableLED::LEDData, LEDConstants::kNumLEDs> inputLED, int r, int g, int b, float duration);
    private:
        frc::AddressableLED m_led{LEDConstants::kLEDsPort};
        std::array<frc::AddressableLED::LEDData, LEDConstants::kNumLEDs> m_ledBuffer;
};
