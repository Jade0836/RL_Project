#ifndef KDL_CONTROL_H
#define KDL_CONTROL_H

#include "Eigen/Dense"
#include "kdl_robot.h"
#include "utils.h"

class KDLController
{
public:
    explicit KDLController(KDLRobot &robot);

    Eigen::VectorXd idCntr(KDL::JntArray &_qd,
                           KDL::JntArray &_dqd,
                           KDL::JntArray &_ddqd,
                           double _Kp, double _Kd);

    Eigen::VectorXd idCntr(const KDL::Frame &desPos,
                           const KDL::Twist &desVel,
                           const KDL::Twist &desAcc,
                           const Eigen::VectorXd &qHome,
                           double Kpp, double Kpo,
                           double Kdp, double Kdo,
                           double Kpn, double Kdn,
                           double payload_mass = 0.0);

private:
    static Eigen::VectorXd clampTorque(const Eigen::VectorXd &tau);

    KDLRobot *robot_;
};

#endif
