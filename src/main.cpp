#include <Arduino.h>
#include <can/core.hpp>
#include <can/peripheral.hpp>
#include <limits>
#include <memory>
#include <ps5Controller.h>

constexpr auto CAN_READ_INTERVAL_MICROS = 10000;
constexpr auto CAN_WRITE_INTERVAL_MICROS = 10000;
constexpr auto BT_READ_INTERVAL_MICROS = 10000;

auto can_communicator = std::make_unique<can::CanCommunicator>(); // 0x000のID受信用

void setup() {
    Serial.begin(115200);

    // 最上位層でtry-catchでエラーをキャッチすることで、エラーが発生した場合でもプログラムが停止しないようにする目論見
    // これでもなぜかときどきエラーでプログラム止まるのは謎
    try {
        // PS5コントローラの初期化
        ps5.begin("7c:66:ef:84:dc:16");

        // MOSFETの電源をON
        pinMode(27, OUTPUT);
        digitalWrite(27, HIGH);
        can_communicator->setup();
    } catch (const std::exception &e) {
        Serial.print("Unhandled error in setup: ");
        Serial.println(e.what());
    }
}

void loop() {
    static auto last_can_read = micros();
    static auto last_can_write = micros();
    static auto last_bt_read = micros();

    static float motor_y_power = 0.0f; // y軸モーターの出力（-100.0〜100.0）
    static float motor_x_power = 0.0f; // x軸モーターの出力（-100.0〜100.0）

    auto now = micros();

    if (!can_communicator) {
        Serial.println("CAN communicator is null");
        return;
    }

    if (now - last_can_read >= CAN_READ_INTERVAL_MICROS) {
        last_can_read = now;
    }

    if (now - last_can_write >= CAN_WRITE_INTERVAL_MICROS) {
        last_can_write = now;

        can_communicator->transmit(
            can::CanTxMessageBuilder()
                .set_dest(can::CanDest::dc_0)
                .set_command(0x01)
                .set_value(static_cast<int32_t>(motor_y_power * std::numeric_limits<int32_t>::max() / 100.0f))
                .set_omake_0(0xAA)
                .build());
    }

    if (now - last_bt_read >= BT_READ_INTERVAL_MICROS) {
        last_bt_read = now;

        if (ps5.isConnected()) {
            motor_y_power = static_cast<float>(ps5.RStickY()) * 30.0f / 128.0f;
            Serial.print("Motor power: ");
            Serial.println(motor_y_power);
        }
    }

    delayMicroseconds(1);
}
