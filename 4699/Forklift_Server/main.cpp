#include "Server.h"
#include "Motor.h"
#include "Aruco.h"
#include <iostream>
#include <thread>
#include <vector>
#include <chrono>
#include <cmath>
#include <opencv2/opencv.hpp>

// ---------- MARKER IDs ----------
#define PICKUP_ID_1      5
#define PICKUP_ID_2     38
#define PICKUP_ID_3     62 //62 actual
#define DEPOSIT_ID_1   196
#define DEPOSIT_ID_2   204 //203 actually

// ---------- ALIGNMENT ----------
#define CENTER_X       320    // frame centre, 320px wide
#define CENTER_TOL      100      // normal driving tolerance
#define PICKUP_TOL      16      // tighter tolerance before pickup
#define DEPOSIT_TOL     28      // tighter tolerance before deposit

// ---------- AREA THRESHOLDS ----------
#define PICKUP_AREA_MIN   16000.0f
#define DEPOSIT_AREA_MIN  5290.0f

// ---------- TIMING (ms) ----------
#define AUTO_ALIGN_MS       50
#define AUTO_FORWARD_MS    100
#define AUTO_SCAN_MS       150
#define AUTO_SCAN_MAX        4
#define AUTO_SETTLE_MS     50

// ---------- FINAL PICKUP / DEPOSIT CHECK ----------
#define PICKUP_STABLE_REQ   4
#define DEPOSIT_STABLE_REQ  3
#define PICKUP_NUDGE_MS    45
#define PICKUP_NUDGE_PWM   60
#define DEPOSIT_NUDGE_MS   45
#define DEPOSIT_NUDGE_PWM  60

// ---------- SERVO ----------
#define SERVO_AUTO_LIFT 1550

// ---------- LOCKING ----------
#define LOCK_LOST_MAX 10

// ---------- MODE / STATE ----------
enum class Mode  { MANUAL, AUTO };
enum class State { PICKUP, BACKUP, TURN, DEPOSIT, DONE };

static long ms_since(std::chrono::steady_clock::time_point t) {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - t).count();
}

static bool isPickupMarker(int id) {
    return id == PICKUP_ID_1 || id == PICKUP_ID_2 || id == PICKUP_ID_3;
}

static bool isDepositMarker(int id) {
    return id == DEPOSIT_ID_1 || id == DEPOSIT_ID_2;
}

// Finds one target and locks onto its ID.
// pickupTarget = true means look for box markers.
// pickupTarget = false means look for delivery markers.
static const MarkerInfo* findLockedTarget(const std::vector<MarkerInfo>& markers,
                                          bool pickupTarget,
                                          int& lockedId,
                                          int& lostCount)
{
    // If already locked, only follow the same ID
    if (lockedId != -1) {
        for (const auto& m : markers) {
            if (m.id == lockedId) {
                lostCount = 0;
                return &m;
            }
        }

        lostCount++;

        if (lostCount < LOCK_LOST_MAX) {
            return nullptr;
        }

        std::cout << "Auto: lost locked marker ID " << lockedId << ", unlocking\n";
        lockedId = -1;
        lostCount = 0;
    }

    // Not locked yet, only accept if exactly ONE valid marker is visible
    const MarkerInfo* onlyValid = nullptr;
    int validCount = 0;

    for (const auto& m : markers) {
        bool valid = pickupTarget ? isPickupMarker(m.id) : isDepositMarker(m.id);
        if (!valid) continue;

        validCount++;
        onlyValid = &m;
    }

    if (validCount == 1 && onlyValid != nullptr) {
        lockedId = onlyValid->id;
        lostCount = 0;

        if (pickupTarget) {
            std::cout << "Auto: locked onto only pickup marker ID "
                      << lockedId << "\n";
        } else {
            std::cout << "Auto: locked onto only delivery marker ID "
                      << lockedId << "\n";
        }

        return onlyValid;
    }

    if (validCount > 1) {
        if (pickupTarget) {
            std::cout << "Auto: multiple pickup markers visible, waiting\n";
        } else {
            std::cout << "Auto: multiple delivery markers visible, waiting\n";
        }
    }

    return nullptr;
}

static const MarkerInfo* findBestDepositMarker(const std::vector<MarkerInfo>& markers)
{
    const MarkerInfo* leftMost = nullptr;

    for (const auto& m : markers) {
        if (!isDepositMarker(m.id)) continue;

        // Smaller center.x means farther left in the camera image
        if (leftMost == nullptr || m.center.x < leftMost->center.x) {
            leftMost = &m;
        }
    }

    return leftMost;
}

int main()
{
    CServer cmd_server;
    CServer cam_server;
    CMotor  motor;
    CAruco  aruco;

    bool running       = true;
    bool pickup_active = false;

    Mode  mode  = Mode::MANUAL;
    State state = State::PICKUP;

    auto last_drive_time = std::chrono::steady_clock::now();
    bool drive_active = false;

    int  scan_count = 0;
    bool scan_direction = true;

    // Aruco focus locks
    int lockedPickupId = -1;
    int pickupLostCount = 0;

    int lockedDepositId = -1;
    int depositLostCount = 0;

    // Must be centered for a few frames before pickup/deposit
    int pickupStableCount = 0;
    int depositStableCount = 0;

    // ---------- CAMERA ----------
    cv::VideoCapture cap(0);

    if (!cap.isOpened()) {
        std::cout << "Camera failed to open\n";
    } else {
        std::cout << "Camera opened\n";
        cap.set(cv::CAP_PROP_FRAME_WIDTH,  640);
        cap.set(cv::CAP_PROP_FRAME_HEIGHT, 480);
    }

    // ---------- SERVERS ----------
    if (!cmd_server.start(4618)) {
        std::cout << "Failed to start command server\n";
        return -1;
    }

    if (!cam_server.start(4619)) {
        std::cout << "Failed to start camera server\n";
        return -1;
    }

    std::thread cmd_thread(&CServer::run, &cmd_server);
    cmd_thread.detach();

    std::cout << "Servers running. Waiting for PC connections...\n";
    std::cout << "Controls: WASD drive, U/J/K fork, X stop, P pickup\n";
    std::cout << "          M = manual mode, N = auto mode, Q = quit\n";
    std::cout << "Mode: MANUAL\n";

    std::vector<std::string> cmds;

    while (running) {

        // ================================================================
        // CAMERA + ARUCO
        // ================================================================
        cv::Mat frame;
        std::vector<MarkerInfo> markers;

        if (cap.isOpened()) {
            cap >> frame;

            if (!frame.empty()) {
                markers = aruco.detect(frame);
                cam_server.send_image(frame);
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
        }

        // ================================================================
        // AUTO MODE
        // ================================================================
        if (mode == Mode::AUTO && !pickup_active && !frame.empty()) {

            // ---- PICKUP PHASE ----
            if (state == State::PICKUP) {

                const MarkerInfo* target = findLockedTarget(markers, true,
                                                            lockedPickupId,
                                                            pickupLostCount);

                if (target == nullptr) {
                    pickupStableCount = 0;

                    // Scan for box
                    if (scan_count < AUTO_SCAN_MAX) {
                        std::cout << "Auto: scanning for box ("
                                  << scan_count + 1 << "/" << AUTO_SCAN_MAX << ")\n";

                        if (scan_direction) motor.left();
                        else                motor.right();

                        std::this_thread::sleep_for(std::chrono::milliseconds(AUTO_SCAN_MS));
                        motor.stop();

                        scan_count++;

                        std::this_thread::sleep_for(std::chrono::milliseconds(AUTO_SETTLE_MS));
                    } else {
                        scan_direction = !scan_direction;
                        scan_count = 0;
                    }
 } else {
                    scan_count = 0;

                    float err  = target->center.x - CENTER_X;
                    float area = target->area;

                    if (std::abs(err) > CENTER_TOL) {
                        pickupStableCount = 0;

                        // Normal alignment when far or very off center
                        if (err > 0) {
                            std::cout << "Auto: align right, left wheel fwd, ID="
                                      << target->id << " err=" << err << "\n";

                            motor.leftMotorPublic(1, 80);
                            motor.rightMotorPublic(0, 0);
                        } else {
                            std::cout << "Auto: align left, right wheel fwd, ID="
                                      << target->id << " err=" << err << "\n";

                            motor.leftMotorPublic(0, 0);
                            motor.rightMotorPublic(1, 80);
                        }

                        std::this_thread::sleep_for(std::chrono::milliseconds(AUTO_ALIGN_MS));
                        motor.stop();

                        std::this_thread::sleep_for(std::chrono::milliseconds(AUTO_SETTLE_MS));

                    } else if (area < PICKUP_AREA_MIN) {
                        pickupStableCount = 0;

                        // Centered enough for driving, but not close enough yet
                        std::cout << "Auto: approaching locked box ID="
                                  << target->id << " area=" << area << "\n";

                        motor.forward();

                        std::this_thread::sleep_for(std::chrono::milliseconds(AUTO_FORWARD_MS));
                        motor.stop();

                        std::this_thread::sleep_for(std::chrono::milliseconds(AUTO_SETTLE_MS));

                    } else {
                        // Close enough by area, but require tighter centering before pickup
                        if (std::abs(err) > PICKUP_TOL) {
                            pickupStableCount = 0;

                            std::cout << "Auto: close but not centered for pickup, ID="
                                      << target->id << " err=" << err << "\n";

                            // Small nudge correction when close
                            if (err > 0) {
                                motor.leftMotorPublic(1, PICKUP_NUDGE_PWM);
                                motor.rightMotorPublic(0, 0);
                            } else {
                                motor.leftMotorPublic(0, 0);
                                motor.rightMotorPublic(1, PICKUP_NUDGE_PWM);
                            }

                            std::this_thread::sleep_for(std::chrono::milliseconds(PICKUP_NUDGE_MS));
                            motor.stop();

                            std::this_thread::sleep_for(std::chrono::milliseconds(AUTO_SETTLE_MS));

                        } else {
                            pickupStableCount++;

                            std::cout << "Auto: pickup centered frame "
                                      << pickupStableCount << "/" << PICKUP_STABLE_REQ
                                      << " ID=" << target->id
                                      << " err=" << err
                                      << " area=" << area << "\n";

                            if (pickupStableCount >= PICKUP_STABLE_REQ) {
                                std::cout << "Auto: picking up box ID=" << target->id << "\n";

                                pickup_active = true;
                                motor.pickupSequence();
                                pickup_active = false;

                                pickupStableCount = 0;

                                lockedPickupId = -1;
                                pickupLostCount = 0;

                                state = State::BACKUP;

                                scan_count = 0;
                                scan_direction = true;

                                std::cout << "Auto: state -> BACKUP\n";
                            }

                            std::this_thread::sleep_for(std::chrono::milliseconds(AUTO_SETTLE_MS));
                        }
                    }
                }
            }
            // ---- BACKUP PHASE ----
            else if (state == State::BACKUP) {
                std::cout << "Auto: backing up\n";

                motor.backward();
                std::this_thread::sleep_for(std::chrono::milliseconds(600));
                motor.stop();

                state = State::TURN;

                std::cout << "Auto: state -> TURN\n";

                std::this_thread::sleep_for(std::chrono::milliseconds(AUTO_SETTLE_MS));
            }

           else if (state == State::TURN) {

    // Turn until ANY delivery marker is seen
const MarkerInfo* deliveryTarget = findBestDepositMarker(markers);

if (deliveryTarget == nullptr) {
    std::cout << "Auto: turning until delivery marker is seen\n";

    motor.right();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    motor.stop();

    std::this_thread::sleep_for(std::chrono::milliseconds(AUTO_SETTLE_MS));

} else {
    std::cout << "Auto: delivery marker found, ID="
              << deliveryTarget->id
              << ", state -> DEPOSIT\n";

    motor.stop();

    // Lock onto this delivery marker for the deposit phase
    lockedDepositId = deliveryTarget->id;
    depositLostCount = 0;
    depositStableCount = 0;

    state = State::DEPOSIT;

    scan_count = 0;
    scan_direction = true;

                    //    motor.leftMotorPublic(-1, 100);
                    //    motor.rightMotorPublic(1, 100);
                    //    std::this_thread::sleep_for(std::chrono::milliseconds(300));


                        motor.leftMotorPublic(1, 100);
                        motor.rightMotorPublic(1, 100);
                        std::this_thread::sleep_for(std::chrono::milliseconds(2500));
                        motor.leftMotorPublic(1, 100);
                        motor.rightMotorPublic(-1, 100);
                        std::this_thread::sleep_for(std::chrono::milliseconds(200));
                        motor.stop();
    std::this_thread::sleep_for(std::chrono::milliseconds(AUTO_SETTLE_MS));
}

}



             // ---- DEPOSIT PHASE ----
            else if (state == State::DEPOSIT) {

                const MarkerInfo* target = findLockedTarget(markers, false,
                                                            lockedDepositId,
                                                            depositLostCount);

                if (target == nullptr) {
                    depositStableCount = 0;

                    // Scan for delivery marker
                    if (scan_count < AUTO_SCAN_MAX) {
                        std::cout << "Auto: scanning for delivery ("
                                  << scan_count + 1 << "/" << AUTO_SCAN_MAX << ")\n";

                        if (scan_direction) motor.left();
                        else                motor.right();

                        std::this_thread::sleep_for(std::chrono::milliseconds(AUTO_SCAN_MS));
                        motor.stop();

                        scan_count++;

                        std::this_thread::sleep_for(std::chrono::milliseconds(AUTO_SETTLE_MS));
                    } else {
                        scan_direction = !scan_direction;
                        scan_count = 0;
                    }

                } else {
                    scan_count = 0;

                    float err  = target->center.x - CENTER_X;
                    float area = target->area;

                    if (std::abs(err) > CENTER_TOL) {
                        depositStableCount = 0;

                        if (err > 0) {
                            std::cout << "Auto: align right to delivery, left wheel fwd, ID="
                                      << target->id << " err=" << err << "\n";

                            motor.leftMotorPublic(1, 80);
                            motor.rightMotorPublic(-1, 20);
                        } else {
                            std::cout << "Auto: align left to delivery, right wheel fwd, ID="
                                      << target->id << " err=" << err << "\n";

                            motor.leftMotorPublic(-1, 20);
                            motor.rightMotorPublic(1, 80);
                        }
 std::this_thread::sleep_for(std::chrono::milliseconds(AUTO_ALIGN_MS));
                        motor.stop();

                        std::this_thread::sleep_for(std::chrono::milliseconds(AUTO_SETTLE_MS));

                    } else if (area < DEPOSIT_AREA_MIN) {
                        depositStableCount = 0;

                        std::cout << "Auto: approaching locked delivery ID="
                                  << target->id << " area=" << area << "\n";
                        motor.leftMotorPublic(1, 50);
                        motor.rightMotorPublic(1, 50);
                        std::this_thread::sleep_for(std::chrono::milliseconds(200));
                        motor.stop();

                        std::this_thread::sleep_for(std::chrono::milliseconds(AUTO_SETTLE_MS));

                    } else {
                        // Close enough, but require tighter centering before deposit
                        if (std::abs(err) > DEPOSIT_TOL) {
                            depositStableCount = 0;

                            std::cout << "Auto: close but not centered for deposit, ID="
                                      << target->id << " err=" << err << "\n";

                            if (err > 0) {
                                motor.leftMotorPublic(1, DEPOSIT_NUDGE_PWM);
                                motor.rightMotorPublic(0, 0);
                            } else {
                                motor.leftMotorPublic(0, 0);
                                motor.rightMotorPublic(1, DEPOSIT_NUDGE_PWM);
                            }

                            std::this_thread::sleep_for(std::chrono::milliseconds(DEPOSIT_NUDGE_MS));
                            motor.stop();

                            std::this_thread::sleep_for(std::chrono::milliseconds(AUTO_SETTLE_MS));

                        } else {
                            depositStableCount++;

                            std::cout << "Auto: deposit centered frame "
                                      << depositStableCount << "/" << DEPOSIT_STABLE_REQ
                                      << " ID=" << target->id
                                      << " err=" << err
                                      << " area=" << area << "\n";

                            if (depositStableCount >= DEPOSIT_STABLE_REQ) {
                                std::cout << "Auto: depositing at delivery ID=" << target->id << "\n";

                                pickup_active = true;
                                motor.depositSequence();
                                pickup_active = false;

                                depositStableCount = 0;

                                lockedDepositId = -1;
                                depositLostCount = 0;

                                state = State::DONE;

                                std::cout << "Auto: state -> DONE\n";
                            }

                            std::this_thread::sleep_for(std::chrono::milliseconds(AUTO_SETTLE_MS));
                        }
                    }
                }
            }

            // ---- DONE / TURN AROUND AND REPEAT ----
else if (state == State::DONE) {
    std::cout << "Auto: deposited, turning around to find next box\n";

    motor.stop();

    // Reset pickup lock
    lockedPickupId = -1;
    pickupLostCount = 0;
    pickupStableCount = 0;

    // Reset delivery lock
    lockedDepositId = -1;
    depositLostCount = 0;
    depositStableCount = 0;

    scan_count = 0;
    scan_direction = true;

    // Turn around after delivery
    motor.leftMotorPublic(1, 70);
    motor.rightMotorPublic(-1, 70);
    std::this_thread::sleep_for(std::chrono::milliseconds(1200));
    motor.stop();

    std::this_thread::sleep_for(std::chrono::milliseconds(AUTO_SETTLE_MS));

    // Stay in AUTO and look for another box
    state = State::PICKUP;

    std::cout << "Auto: state -> PICKUP, repeating auto cycle\n";
}
        }

        // ================================================================
        // COMMANDS
        // ================================================================
        if (!pickup_active) {
            cmd_server.get_cmd(cmds);

            for (const std::string& cmd : cmds) {
                std::cout << "Cmd: " << cmd << std::endl;

                if (cmd == "m") {
                    mode  = Mode::MANUAL;
                    state = State::PICKUP;

                    motor.stop();

                    drive_active = false;
                    scan_count = 0;
                    scan_direction = true;

                    lockedPickupId = -1;
                    pickupLostCount = 0;
                    pickupStableCount = 0;

                    lockedDepositId = -1;
                    depositLostCount = 0;
                    depositStableCount = 0;

                    std::cout << "Mode: MANUAL\n";
                    continue;
                }

                if (cmd == "n") {
                    mode  = Mode::AUTO;
                    state = State::PICKUP;

                    motor.stop();

                    drive_active = false;
                    scan_count = 0;
                    scan_direction = true;

                    lockedPickupId = -1;
                    pickupLostCount = 0;
                    pickupStableCount = 0;

                    lockedDepositId = -1;
                    depositLostCount = 0;
                    depositStableCount = 0;

                    std::cout << "Mode: AUTO\n";
                    continue;
                }

                if (cmd == "q") {
                    running = false;
                    break;
                }

                if (mode == Mode::MANUAL) {
                    if (cmd == "w") {
                        motor.forward();
                        drive_active = true;
                        last_drive_time = std::chrono::steady_clock::now();
                    }
                    else if (cmd == "s") {
                        motor.backward();
                        drive_active = true;
                        last_drive_time = std::chrono::steady_clock::now();
                    }
                    else if (cmd == "a") {
                        motor.left();
                        drive_active = true;
                        last_drive_time = std::chrono::steady_clock::now();
                    }
                    else if (cmd == "d") {
                        motor.right();
                        drive_active = true;
                        last_drive_time = std::chrono::steady_clock::now();
                    }
                    else if (cmd == "x") {
                        motor.stop();
                        drive_active = false;
                    }
                    else if (cmd == "u") {
                        motor.forkUpStep();
                    }
                    else if (cmd == "j") {
                        motor.forkDownStep();
                    }
                    else if (cmd == "k") {
                        motor.forkCenter();
                    }
                    else if (cmd == "p") {
                        pickup_active = true;
                        motor.pickupSequence();
                        pickup_active = false;
                    }
                }
            }
cmds.clear();
        }

        // ================================================================
        // AUTO STOP, manual drive only
        // ================================================================
        if (mode == Mode::MANUAL && drive_active && !pickup_active) {
            if (ms_since(last_drive_time) > 150) {
                motor.stop();
                drive_active = false;
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    std::cout << "Cleaning up...\n";

    motor.stop();
    motor.forkCenter();

    cmd_server.stop();
    cam_server.stop();

    if (cap.isOpened()) {
        cap.release();
    }

    cv::destroyAllWindows();

    std::cout << "Shutdown complete.\n";

    return 0;
}
