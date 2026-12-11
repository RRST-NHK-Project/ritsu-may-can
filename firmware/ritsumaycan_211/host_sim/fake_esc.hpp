#pragma once
void fakeEscPower(int motor, bool on);
void fakeEscRunaway(int motor, bool on);
void fakeCanBusOff(); // CAN を Bus-Off にする（ファームが戻すまで何も送れない）
