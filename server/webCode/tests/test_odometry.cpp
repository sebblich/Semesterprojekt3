#include "minitest.hpp"
#include <cmath>
#include "odometry.hpp"

// Hjul: 56 mm i diameter, 120 mm mellem hjulene, 360 ticks pr. omdrejning
static Odometry makeOdo() { return Odometry(56.0, 120.0, 360.0); }

// MT-05
TEST(Odometry, LigeFremGiverKunAendringIX) {
    auto o = makeOdo();
    o.update(360, 360);                                     // én omdrejning på begge hjul
    EXPECT_NEAR(o.pose().x_mm, M_PI * 56.0, 1e-6);          // omkreds
    EXPECT_NEAR(o.pose().y_mm, 0.0, 1e-9);
    EXPECT_NEAR(o.pose().theta_rad, 0.0, 1e-9);
}

// MT-06
TEST(Odometry, DrejningPaaStedetAendrerKunRetning) {
    auto o = makeOdo();
    o.update(-100, 100);
    EXPECT_NEAR(o.pose().x_mm, 0.0, 1e-9);
    EXPECT_NEAR(o.pose().y_mm, 0.0, 1e-9);
    const double expected = (200.0 * M_PI * 56.0 / 360.0) / 120.0;
    EXPECT_NEAR(o.pose().theta_rad, expected, 1e-9);
}

// MT-07 (håndregnet: halv cirkel med radius R giver x=0, y=2R)
TEST(Odometry, KurveStemmerMedHaandregnetResultat) {
    auto o = makeOdo();
    // Mange små skridt, så den numeriske fejl bliver lille.
    // Venstre hjul rækker r_L = R - b/2, højre r_R = R + b/2, begge over vinklen pi.
    const double R = 300.0, b = 120.0;
    const double mmPerTick = M_PI * 56.0 / 360.0;
    const int steps = 1000;
    const double dL = (R - b / 2) * M_PI / steps / mmPerTick;
    const double dR = (R + b / 2) * M_PI / steps / mmPerTick;
    double accL = 0, accR = 0;
    for (int i = 0; i < steps; ++i) {                       // afrund ticks, men bevar resten
        accL += dL; accR += dR;
        int tl = static_cast<int>(std::lround(accL)); accL -= tl;
        int tr = static_cast<int>(std::lround(accR)); accR -= tr;
        o.update(tl, tr);
    }
    EXPECT_NEAR(o.pose().theta_rad, M_PI, 0.02);
    EXPECT_NEAR(o.pose().x_mm, 0.0, 5.0);                   // tolerance 5 mm
    EXPECT_NEAR(o.pose().y_mm, 2 * R, 5.0);
}

