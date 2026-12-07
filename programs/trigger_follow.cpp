// Trigger (moteus id 4) follows wrist joint 3. Start with J3 and the trigger both pointed down.
#include "haptic_wrist/haptic_wrist.h"

#include <chrono>
#include <csignal>
#include <iostream>
#include <thread>

static volatile std::sig_atomic_t g_stop = 0;
static void onSignal(int) { g_stop = 1; }

int main() {
    std::signal(SIGINT, onSignal);

    haptic_wrist::HapticWrist hw;
    hw.gravityCompensate(false);
    hw.run();
    hw.followAux(true);

    while (!g_stop && hw.isRunning()) {
        std::cout << "J3 " << hw.getPosition()(2) << " rad | trigger " << hw.getAuxPosition() << " rad | squeeze "
                  << hw.getAuxSqueeze() << " rad" << std::endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }

    hw.stop();
    return 0;
}
