#include <webots/Robot.hpp>
#include <webots/Motor.hpp>
#include <webots/DistanceSensor.hpp>
#include <iostream>
#include <limits>
using namespace std ;
using namespace webots;

int main(int argc, char **argv) {
  Robot *robot = new Robot();  // from namespace weebot
  int timeStep = static_cast<int>(robot->getBasicTimeStep());

  Motor *leftMotor = dynamic_cast<Motor *>(robot->getDevice("left wheel motor")); // from namespace weebot return device obj then dynamci cast convert it to mottor obj 
  Motor *rightMotor = dynamic_cast<Motor *>(robot->getDevice("right wheel motor")); // from namespace weebot
  if (!leftMotor || !rightMotor) {
    delete robot;
    return 1;
  }

  leftMotor->setPosition(std::numeric_limits<double>::infinity());
  rightMotor->setPosition(std::numeric_limits<double>::infinity());
  
  leftMotor->setVelocity(0.0);
  rightMotor->setVelocity(0.0);

  const char *gsNames[3] = {"gs0", "gs1", "gs2"};
  DistanceSensor *gs[3] = {nullptr, nullptr, nullptr};
  for (int i = 0; i < 3; i++) {
    gs[i] = dynamic_cast<DistanceSensor *>(robot->getDevice(gsNames[i]));
    if (gs[i]) gs[i]->enable(timeStep);
  }

  DistanceSensor *ps0 = dynamic_cast<DistanceSensor *>(robot->getDevice("ps0"));
  DistanceSensor *ps7 = dynamic_cast<DistanceSensor *>(robot->getDevice("ps7"));
  if (ps0) ps0->enable(timeStep);
  if (ps7) ps7->enable(timeStep);

  const double baseSpeed = 3.0;
  const double searchSpeed = 1.6;
  // عتبة مضبوطة بين قراءة الخط (~547) وقراءة الساحة (~858)
  const double threshold = 700.0;

  // -1 = كان الخط لليسار، +1 = كان الخط لليمين
  int lastDirection = 1;

  while (robot->step(timeStep) != -1) {
    double frontRight = ps0 ? ps0->getValue() : 0.0;
    double frontLeft = ps7 ? ps7->getValue() : 0.0;

    // 1. إيقاف فوري قرب الجدار
    if (frontRight > 100.0 || frontLeft > 100.0) {
      leftMotor->setVelocity(0.0);
      rightMotor->setVelocity(0.0);
      continue;
    }

    if (!gs[0] || !gs[1] || !gs[2]) {
      leftMotor->setVelocity(0.0);
      rightMotor->setVelocity(0.0);
      continue;
    }

    double leftVal = gs[0]->getValue();
    double centerVal = gs[1]->getValue();
    double rightVal = gs[2]->getValue();

    bool leftOnLine = leftVal < threshold;
    bool centerOnLine = centerVal < threshold;
    bool rightOnLine = rightVal < threshold;

    double leftSpeed = 0.0;
    double rightSpeed = 0.0;

    if (centerOnLine) {
      // الخط في المنتصف: سير مستقيم
      leftSpeed = baseSpeed;
      rightSpeed = baseSpeed;
    } else if (leftOnLine) {
      // الخط منحرف لليسار: توجيه لليسار وتسجيل الاتجاه
      lastDirection = -1;
      leftSpeed = 0.3 * baseSpeed;
      rightSpeed = baseSpeed;
    } else if (rightOnLine) {
      // الخط منحرف لليمين: توجيه لليمين وتسجيل الاتجاه
      lastDirection = 1;
      leftSpeed = baseSpeed;
      rightSpeed = 0.3 * baseSpeed;
    } else {
      // لا يوجد خط: دوران في المكان للبحث عن الخط
      if (lastDirection < 0) {
        leftSpeed = -searchSpeed;
        rightSpeed = searchSpeed;
      } else {
        leftSpeed = searchSpeed;
        rightSpeed = -searchSpeed;
      }
    }

    leftMotor->setVelocity(leftSpeed);
    rightMotor->setVelocity(rightSpeed);

    std::cout << "gs0=" << leftVal
              << " gs1=" << centerVal
              << " gs2=" << rightVal
              << " | L=" << leftSpeed
              << " R=" << rightSpeed << std::endl;
  }

  delete robot;
  return 0;
}