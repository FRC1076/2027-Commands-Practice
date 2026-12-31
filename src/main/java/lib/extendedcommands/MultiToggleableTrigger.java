// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package lib.extendedcommands;

import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;

/** Creates a Toggleable Trigger, which switches from true to false and false to true
 *  whenever the passed in Trigger's onTrue() is triggered.
 */
public class MultiToggleableTrigger {
    private Trigger[] baseTriggers;
    private boolean[] internalStates;

    /**
     * Creates a ToggleableTrigger.
     * 
     * @param base The trigger to use to switch the ToggleableTrigger
     */
    public MultiToggleableTrigger(Trigger... bases) {
        baseTriggers = bases;
        internalStates = new boolean[baseTriggers.length];
        for (int i = 0; i < internalStates.length; i++) {
            internalStates[i] = false;
        }

        for (int i = 0; i < baseTriggers.length; i++) {
            final int index = i;
            baseTriggers[index].onTrue(
                Command.noRequirements(coroutine -> selectTrueIndex(index)).named("toggleInternalTrigger")
            );
        }
    }

    public Trigger getToggledTrigger(int index) {
        return new Trigger(() -> internalStates[index]);
    }

    private void selectTrueIndex(int index) {
        for (int i = 0; i < internalStates.length; i++) {
            internalStates[i] = false;
        }
        internalStates[index] = true;
    }

    public boolean getState(int index) {
        return internalStates[index];
    }

    public Trigger getBaseTrigger(int index) {
        return baseTriggers[index];
    }
}
