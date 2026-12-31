// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package lib.hardware.hid;

import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandXboxController;

public class SamuraiXboxController extends CommandXboxController {
    public SamuraiXboxController(int port) {
        super(port);
    }

    public Trigger leftActive() {
        return new Trigger(() -> (getLeftX() != 0 || getLeftY() != 0));
    }

    public Trigger rightActive() {
        return new Trigger(() -> (getRightX() != 0 || getRightY() != 0));
    }
}