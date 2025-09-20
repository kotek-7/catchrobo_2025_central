#include <Arduino.h>
#include <can/core.hpp>
#include <can/peripheral.hpp>
#include <limits>
#include <memory>
#include <ps5Controller.h>

constexpr gpio_num_t LED_PIN = GPIO_NUM_32; // 動力表示LED
constexpr auto CAN_READ_INTERVAL_MICROS = 10000;
constexpr auto BT_READ_INTERVAL_MICROS = 100000;
constexpr uint32_t LOG_INTERVAL = 100;

auto can_communicator = std::make_unique<can::CanCommunicator>(); // 0x000のID受信用

void setup() {
    Serial.begin(115200);
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, HIGH); // 動力表示LEDを点灯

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
    static uint8_t loop_counter = 0;
    loop_counter++;
    static auto last_can_read = micros();
    static auto last_bt_read = micros();
    static uint8_t conveyor_state = 0; // 0: 停止, 1: 右回転, 2: 左回転
    static bool l1_previous = false;
    static bool r1_previous = false;

    auto now = micros();

    if (!can_communicator) {
        Serial.println("CAN communicator is null");
        return;
    }

    if (now - last_can_read >= CAN_READ_INTERVAL_MICROS) {
        last_can_read = now;
    }

    if (now - last_bt_read >= BT_READ_INTERVAL_MICROS) {
        last_bt_read = now;

        if (ps5.isConnected()) {
            // x軸制御
            const int8_t l_stick_x = ps5.LStickX();
            const int8_t cropped_l_stick_x = l_stick_x > 10 || l_stick_x < -10 ? l_stick_x : 0;
            const float motor_x_power = static_cast<float>(cropped_l_stick_x) * 30.0f / 128.0f;
            if (loop_counter % LOG_INTERVAL == 0) {
                Serial.print("Motor power x: ");
                Serial.println(motor_x_power);
            }
            can_communicator->transmit(
                can::CanTxMessageBuilder()
                    .set_dest(can::CanDest::dcmd)
                    .set_command(0x01) // 0x01はx軸モーター制御コマンド
                    .set_value(static_cast<int32_t>(motor_x_power * std::numeric_limits<int32_t>::max() / 100.0f))
                    .build());
            delay(1);

            // y軸制御
            const int8_t l_stick_y = ps5.LStickY();
            const int8_t cropped_l_stick_y = l_stick_y > 10 || l_stick_y < -10 ? l_stick_y : 0;
            const float motor_y_power = static_cast<float>(cropped_l_stick_y) * 30.0f / 128.0f;
            if (loop_counter % LOG_INTERVAL == 0) {
                Serial.print("Motor power y: ");
                Serial.println(motor_y_power);
            }
            can_communicator->transmit(
                can::CanTxMessageBuilder()
                    .set_dest(can::CanDest::dcmd)
                    .set_command(0x00) // 0x00はy軸モーター制御コマンド
                    .set_value(static_cast<int32_t>(motor_y_power * std::numeric_limits<int32_t>::max() / 100.0f))
                    .build());

            // コンベア制御
            if (ps5.R1() && !r1_previous) {
                r1_previous = true;
                float conveyor_power = 0.0f;
                if (conveyor_state == 0) {
                    // 停止中なら正転
                    conveyor_state = 1;
                    conveyor_power = 30.0f;
                } else if (conveyor_state == 1) {
                    // 正転中なら継続
                    conveyor_state = 1;
                    conveyor_power = 30.0f;
                } else if (conveyor_state == 2) {
                    // 逆転中なら停止
                    conveyor_state = 0;
                    conveyor_power = 0.0f;
                }

                Serial.print("R1 pressed. ");
                Serial.print("Conveyor power: ");
                Serial.println(conveyor_power);
                can_communicator->transmit(
                    can::CanTxMessageBuilder()
                        .set_dest(can::CanDest::dcmd)
                        .set_command(0x02) // 0x02はコンベア制御コマンド
                        .set_value(static_cast<int32_t>(conveyor_power * std::numeric_limits<int32_t>::max() / 100.0f))
                        .build());
            } else if (!ps5.R1()) {
                r1_previous = false;
            }

            if (ps5.L1() && !l1_previous) {
                l1_previous = true;
                float conveyor_power = 0.0f;
                if (conveyor_state == 0) {
                    // 停止中なら逆転
                    conveyor_state = 2;
                    conveyor_power = -30.0f;
                } else if (conveyor_state == 1) {
                    // 正転中なら停止
                    conveyor_state = 0;
                    conveyor_power = 0.0f;
                } else if (conveyor_state == 2) {
                    // 逆転中なら継続
                    conveyor_state = 2;
                    conveyor_power = -30.0f;
                }

                Serial.print("L1 pressed. ");
                Serial.print("Conveyor power: ");
                Serial.println(conveyor_power);
                can_communicator->transmit(
                    can::CanTxMessageBuilder()
                        .set_dest(can::CanDest::dcmd)
                        .set_command(0x02) // 0x02はコンベア制御コマンド
                        .set_value(static_cast<int32_t>(conveyor_power * std::numeric_limits<int32_t>::max() / 100.0f))
                        .build());
            } else if (!ps5.L1()) {
                l1_previous = false;
            }

            // Rスティック上でハンド上昇
            if (ps5.RStickY() > 10) {
                can_communicator->transmit(
                    can::CanTxMessageBuilder()
                        .set_dest(can::CanDest::svmd)
                        .set_value(static_cast<uint32_t>(1.0f * std::numeric_limits<uint32_t>::max() / 270))
                        .build());
                Serial.println("Hand up command sent");
            }

            // Rスティック下でハンド下降
            if (ps5.RStickY() < -10) {
                can_communicator->transmit(
                    can::CanTxMessageBuilder()
                        .set_dest(can::CanDest::svmd)
                        .set_value(static_cast<uint32_t>(270.0f * std::numeric_limits<uint32_t>::max() / 270))
                        .build());
                Serial.println("Hand down command sent");
            }

            // Circleボタンで電磁弁開
            if (ps5.Circle()) {
                can_communicator->transmit(can::CanTxMessageBuilder()
                                               .set_dest(can::CanDest::slvd)
                                               .set_command(0x00) // 電磁弁開
                                               .build());
                Serial.println("Solenoid valve open command sent");
            }

            // Crossボタンで電磁弁閉
            if (ps5.Cross()) {
                can_communicator->transmit(can::CanTxMessageBuilder()
                                               .set_dest(can::CanDest::slvd)
                                               .set_command(0x01) // 電磁弁閉
                                               .build());
                Serial.println("Solenoid valve close command sent");
            }
        }

        delayMicroseconds(1);
    }
}