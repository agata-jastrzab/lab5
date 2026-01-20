#include <algorithm>
#include <cassert>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

using namespace std;

static double clamp(double x, double lo, double hi) {
    return max(lo, min(hi, x));
}

static double kmh(double ms) { return ms * 3.6; }

enum class DriveMode { Manual, Auto };

struct ShiftDecision {
    int targetGear;
};

class Transmission {
public:
    Transmission(vector<double> gearRatios, double finalDrive, double efficiency = 0.92)
        : gears_(move(gearRatios)), finalDrive_(finalDrive), eff_(efficiency) {
        assert(!gears_.empty());
        for (double g : gears_) assert(g > 0.0);
        assert(finalDrive_ > 0.0);
        eff_ = clamp(eff_, 0.0, 1.0);
    }

    int gearCount() const { return (int)gears_.size(); }

    int clampGear(int g) const {
        return (int)clamp((double)g, 1.0, (double)gearCount());
    }

    double totalRatio(int gear) const {
        gear = clampGear(gear);
        return gears_[gear - 1] * finalDrive_;
    }

    double efficiency() const { return eff_; }

private:
    vector<double> gears_;
    double finalDrive_;
    double eff_;
};

class Engine {
public:
    Engine(double idleRpm, double redlineRpm, double maxTorqueNm)
        : idleRpm_(idleRpm), redlineRpm_(redlineRpm), maxTorqueNm_(maxTorqueNm) {}

    double idleRpm() const { return idleRpm_; }
    double redlineRpm() const { return redlineRpm_; }

    double torqueNm(double rpm, double throttle) const {
        throttle = clamp(throttle, 0.0, 1.0);
        rpm = max(rpm, idleRpm_);

        const double peakRpm = 4200.0;
        const double minRpm  = idleRpm_;
        const double maxRpm  = redlineRpm_;

        double shape = 0.0;
        if (rpm <= peakRpm) {
            shape = (rpm - minRpm) / (peakRpm - minRpm);
        } else {
            shape = 1.0 - (rpm - peakRpm) / (maxRpm - peakRpm);
        }
        shape = clamp(shape, 0.0, 1.0);

        const double base = 0.25;
        return maxTorqueNm_ * (base + (1.0 - base) * shape) * throttle;
    }

private:
    double idleRpm_;
    double redlineRpm_;
    double maxTorqueNm_;
};

class Car; 

class ShiftPolicy {
public:
    virtual ~ShiftPolicy() = default;
    virtual ShiftDecision decide(const Car& car) = 0;
    virtual const char* name() const = 0;
};


struct BrakeResult {
    double Fbrake;      
    bool absActive;
};

class IBrakeSystem {
public:
    virtual ~IBrakeSystem() = default;
    virtual BrakeResult compute(const Car& car, double brakeCmd, double dt) = 0;
    virtual const char* name() const = 0;
};

class Car {
public:
    Car(Engine engine, Transmission trans)
        : engine_(move(engine)), trans_(move(trans)) {}

    double massKg = 1350.0;
    double wheelRadiusM = 0.31;

    double cRoll = 0.012;
    double CdA = 0.62;
    double rhoAir = 1.225;
    double g = 9.81;
    double drivetrainInertia = 1.06;

    double mu = 0.95;

    double wheelInertia = 1.2; 
    double wheelOmega = 0.0;   

    DriveMode mode = DriveMode::Auto;
    int gear = 1;
    double throttle = 1.0; 
    double brake = 0.0;   
    double speedMS = 0.0;
    double rpm = 900.0;

    bool absEnabled = true;
    bool tcsEnabled = true;
    bool absActive = false;
    bool tcsActive = false;

    const Engine& engine() const { return engine_; }
    int maxGear() const { return trans_.gearCount(); }

    void toggleMode() { mode = (mode == DriveMode::Auto) ? DriveMode::Manual : DriveMode::Auto; }

    void shiftUp()   { gear = trans_.clampGear(gear + 1); }
    void shiftDown() { gear = trans_.clampGear(gear - 1); }
    void setGear(int g) { gear = trans_.clampGear(g); }

    double maxGripForce() const { return mu * massKg * g; }

    double slipRatio() const {
        const double vWheel = wheelOmega * wheelRadiusM;
        const double denom = max(fabs(speedMS), 1.0);
        return (vWheel - speedMS) / denom;
    }

    void update(double dt, IBrakeSystem& brakeSys) {
        dt = max(0.0, dt);

        const double ratio = trans_.totalRatio(gear);
        const double rpmFromWheels = (wheelOmega * ratio) * (60.0 / (2.0 * M_PI));
        rpm = max(engine_.idleRpm(), rpmFromWheels);
        if (rpm > engine_.redlineRpm()) rpm = engine_.redlineRpm();

        double tqEng = engine_.torqueNm(rpm, throttle);
        double tqWheelDrive = tqEng * ratio * trans_.efficiency(); 

        tcsActive = false;
        if (tcsEnabled) {
            const double slip = slipRatio();
            const double slipTh = 0.10; 
            if (slip > slipTh && throttle > 0.05) {
                
                const double k = clamp((slip - slipTh) / 0.25, 0.0, 1.0);
                const double scale = 1.0 - 0.7 * k; 
                tqWheelDrive *= scale;
                tcsActive = true;
            }
        }

        const double F_eng = (wheelRadiusM > 0.0) ? (tqWheelDrive / wheelRadiusM) : 0.0;

        BrakeResult br = brakeSys.compute(*this, brake, dt);
        absActive = br.absActive;
        double F_brake = br.Fbrake;

        const double F_roll = cRoll * massKg * g;
        const double F_drag = 0.5 * rhoAir * CdA * speedMS * speedMS;

        double F_net = F_eng - F_roll - F_drag;

        if (speedMS > 0.01) {
            F_net -= F_brake;
        } else {
            if (F_net < 0.0) F_net = 0.0;
        }

        const double F_max = maxGripForce();
        F_net = clamp(F_net, -F_max, F_max);

        const double a = F_net / (massKg * drivetrainInertia);
        speedMS += a * dt;
        speedMS = max(0.0, speedMS);

        const double tqBrake = F_brake * wheelRadiusM;

        const double targetOmega = (wheelRadiusM > 0.0) ? (speedMS / wheelRadiusM) : 0.0;
        const double coupling = 12.0; 
        const double tqCouple = (targetOmega - wheelOmega) * coupling;

        const double tqNet = tqWheelDrive - tqBrake + tqCouple;

        const double alpha = tqNet / max(0.1, wheelInertia);
        wheelOmega += alpha * dt;
        wheelOmega = max(0.0, wheelOmega);

        assert(isfinite(speedMS));
        assert(isfinite(wheelOmega));
        assert(isfinite(rpm));
    }

private:
    Engine engine_;
    Transmission trans_;
};

class BasicBrake : public IBrakeSystem {
public:
    BrakeResult compute(const Car& car, double brakeCmd, double /*dt*/) override {
        brakeCmd = clamp(brakeCmd, 0.0, 1.0);
        const double Fmax = car.maxGripForce();
        return { brakeCmd * Fmax, false };
    }
    const char* name() const override { return "BASIC"; }
};

class ABSBrakeDecorator : public IBrakeSystem {
public:
    explicit ABSBrakeDecorator(unique_ptr<IBrakeSystem> inner)
        : inner_(move(inner)) {}

    BrakeResult compute(const Car& car, double brakeCmd, double dt) override {
        BrakeResult base = inner_->compute(car, brakeCmd, dt);

        if (!car.absEnabled) {
            base.absActive = false;
            return base;
        }

        const double slip = car.slipRatio();
        const double slipLockTh = -0.12;

        bool lock = (car.speedMS > 3.0 && slip < slipLockTh && brakeCmd > 0.05);

        bool absActive = false;
        if (lock) {
            absActive = true;

            timer_ += dt;
            if (timer_ >= period_) timer_ -= period_;

            if (timer_ < releaseFrac_ * period_) {
                base.Fbrake *= releaseScale_; 
            }
        } else {
            timer_ = 0.0;
        }

        base.absActive = absActive;
        return base;
    }

    const char* name() const override { return "ABS("; }

private:
    unique_ptr<IBrakeSystem> inner_;
    double timer_ = 0.0;
    const double period_ = 0.08;
    const double releaseFrac_ = 0.35;
    const double releaseScale_ = 0.45;
};

class SimpleAutoShiftPolicy : public ShiftPolicy {
public:
    SimpleAutoShiftPolicy(double upRpm, double downRpm)
        : upRpm_(upRpm), downRpm_(downRpm) {
        assert(downRpm_ < upRpm_);
    }

    ShiftDecision decide(const Car& car) override {
        int g = car.gear;

        if (car.rpm >= upRpm_ && g < car.maxGear()) return { g + 1 };
        if (car.rpm <= downRpm_ && g > 1)         return { g - 1 };

        return { g };
    }

    const char* name() const override { return "AUTO"; }

private:
    double upRpm_;
    double downRpm_;
};

class ManualShiftPolicy : public ShiftPolicy {
public:
    ShiftDecision decide(const Car& car) override { return { car.gear }; }
    const char* name() const override { return "MANUAL"; }
};

static void printStatus(const Car& car, const ShiftPolicy& policy) {
    cout << fixed << setprecision(1)
         << "Mode=" << policy.name()
         << " | Gear=" << car.gear
         << " | RPM=" << car.rpm
         << " | Speed=" << kmh(car.speedMS) << " km/h"
         << " | Throttle=" << setprecision(2) << car.throttle
         << " | Brake=" << setprecision(2) << car.brake
         << " | ABS=" << (car.absActive ? "ON" : "OFF")
         << " | TCS=" << (car.tcsActive ? "ON" : "OFF")
         << " | mu=" << setprecision(2) << car.mu
         << "\n";
}

static double simulate0to100(Car car, ShiftPolicy& autoPolicy, IBrakeSystem& brakeSys, double dt = 0.01) {
    car.mode = DriveMode::Auto;
    car.gear = 1;
    car.speedMS = 0.0;
    car.wheelOmega = 0.0;
    car.throttle = 1.0;
    car.brake = 0.0;

    double t = 0.0;
    double maxRpmSeen = 0.0;

    while (kmh(car.speedMS) < 100.0 && t < 60.0) {
        ShiftDecision d = autoPolicy.decide(car);
        car.setGear(d.targetGear);

        car.update(dt, brakeSys);

        maxRpmSeen = max(maxRpmSeen, car.rpm);
        t += dt;
    }

    assert(maxRpmSeen <= car.engine().redlineRpm() + 1e-6);
    return t;
}

static double stopDistanceFrom100(Car car, IBrakeSystem& brakeSys, bool absEnabled, double mu, double dt = 0.005) {
    car.absEnabled = absEnabled;
    car.mu = mu;

    car.mode = DriveMode::Manual;
    car.gear = 3; // dowolnie
    car.speedMS = 100.0 / 3.6;
    car.wheelOmega = (car.wheelRadiusM > 0.0) ? (car.speedMS / car.wheelRadiusM) : 0.0;

    car.throttle = 0.0;
    car.brake = 1.0;

    double x = 0.0;
    double t = 0.0;

    while (car.speedMS > 0.1 && t < 30.0) {
        double v0 = car.speedMS;
        car.update(dt, brakeSys);
        x += v0 * dt;

        assert(isfinite(car.speedMS));
        assert(car.speedMS >= 0.0);

        t += dt;
    }
    return x;
}

int main() {
    Transmission trans({3.60, 2.19, 1.41, 1.12, 0.92, 0.76}, 3.70, 0.92);
    Engine engine(900.0, 6500.0, 260.0);

    Car car(engine, trans);

    unique_ptr<IBrakeSystem> brakeSys = make_unique<ABSBrakeDecorator>(make_unique<BasicBrake>());

    SimpleAutoShiftPolicy autoPolicy(6100.0, 2200.0);
    ManualShiftPolicy manualPolicy;

    {
        car.mode = DriveMode::Manual;
        car.gear = 1;
        car.shiftDown();
        assert(car.gear == 1);
        for (int i = 0; i < 100; i++) car.shiftUp();
        assert(car.gear == car.maxGear());
        cout << "[TEST] Manual bez luzu: OK\n";
    }
    {
        Car testCar(engine, trans);
        double t0100 = simulate0to100(testCar, autoPolicy, *brakeSys);
        assert(t0100 > 5.0 && t0100 < 25.0);
        cout << "[TEST] 0-100 km/h (AUTO): " << fixed << setprecision(2) << t0100 << " s\n";
    }
    {
        Car testCar(engine, trans);
        const double muSlip = 0.25;
        double d_noABS = stopDistanceFrom100(testCar, *brakeSys, false, muSlip);
        double d_ABS   = stopDistanceFrom100(testCar, *brakeSys, true,  muSlip);

       
        assert(d_ABS <= d_noABS * 1.02);
        cout << "[TEST] Stop z 100 km/h (mu=" << muSlip << "): "
             << "bez ABS=" << fixed << setprecision(1) << d_noABS << " m, "
             << "z ABS=" << d_ABS << " m\n";
    }
    {
        Car testCar(engine, trans);
        double d = stopDistanceFrom100(testCar, *brakeSys, true, 0.95);
        assert(isfinite(d));
        cout << "[TEST] Stop z 100 km/h (mu=0.95) dystans=" << fixed << setprecision(1) << d << " m\n";
    }

    cout << "\nSterowanie:\n"
         << "  M - przelacz Auto/Manual\n"
         << "  A - bieg w gore (tylko Manual)\n"
         << "  Z - bieg w dol  (tylko Manual)\n"
         << "  T <0..1> - throttle (np. T 0.7)\n"
         << "  B <0..1> - brake    (np. B 1.0)\n"
         << "  U <mu>   - ustaw przyczepnosc (np. U 0.25)\n"
         << "  X - przelacz ABS (enable/disable)\n"
         << "  C - przelacz TCS (enable/disable)\n"
         << "  S <sec>  - symuluj (np. S 2)\n"
         << "  Q - wyjscie\n\n";

    car.mode = DriveMode::Auto;
    car.gear = 1;
    car.throttle = 1.0;
    car.brake = 0.0;

    ShiftPolicy* current = &autoPolicy;
    printStatus(car, *current);

    string cmd;
    while (true) {
        cout << "> ";
        if (!(cin >> cmd)) break;

        if (cmd == "Q" || cmd == "q") break;

        if (cmd == "M" || cmd == "m") {
            car.toggleMode();
            current = (car.mode == DriveMode::Auto) ? (ShiftPolicy*)&autoPolicy : (ShiftPolicy*)&manualPolicy;

        } else if ((cmd == "A" || cmd == "a") && car.mode == DriveMode::Manual) {
            car.shiftUp();

        } else if ((cmd == "Z" || cmd == "z") && car.mode == DriveMode::Manual) {
            car.shiftDown();

        } else if (cmd == "T" || cmd == "t") {
            double x; cin >> x;
            car.throttle = clamp(x, 0.0, 1.0);

        } else if (cmd == "B" || cmd == "b") {
            double x; cin >> x;
            car.brake = clamp(x, 0.0, 1.0);

        } else if (cmd == "U" || cmd == "u") {
            double x; cin >> x;
            car.mu = clamp(x, 0.05, 1.2);

        } else if (cmd == "X" || cmd == "x") {
            car.absEnabled = !car.absEnabled;

        } else if (cmd == "C" || cmd == "c") {
            car.tcsEnabled = !car.tcsEnabled;

        } else if (cmd == "S" || cmd == "s") {
            double sec; cin >> sec;
            sec = max(0.0, sec);
            const double dt = 0.01;
            int steps = (int)round(sec / dt);

            for (int i = 0; i < steps; i++) {
                if (car.mode == DriveMode::Auto) {
                    ShiftDecision d = autoPolicy.decide(car);
                    car.setGear(d.targetGear);
                }
                car.update(dt, *brakeSys);
            }

        } else {
            cout << "Nieznana komenda.\n";
        }

        printStatus(car, *current);
    }

    return 0;
}
