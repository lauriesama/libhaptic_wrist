
#include "haptic_wrist/haptic_wrist.h"
#include "haptic_wrist/handle.h"
#include <iostream>
#include <unistd.h>

int main(int argc, char** argv) {

    haptic_wrist::HapticWrist hw;
    hw.gravityCompensate(false);
    hw.run();
    haptic_wrist::Handle handle;

    // Let the control loop get a valid state before capturing the hold setpoint
    sleep(1);
    hw.hold(true);
    hw.holdAux(true);

    while (hw.isRunning()) {
        std::cout << "position: " << hw.getPosition().transpose()
                  << " | aux: " << hw.getAuxPosition() << std::endl;

        handle.poll();
        if (boost::optional<haptic_wrist::handle_type> opt_handle = handle.getHandle()) {
            haptic_wrist::handle_type h = *opt_handle; 

            std::cout << "bumper: " << h[0] 
                    << " | trigger: " << h[1] << std::endl;
        }

        sleep(1);
    }

    std::cout << "Control loop stopped; exiting." << std::endl;
    hw.stop();
    return 0;
}
