#include "kdl_control.h"

KDLController::KDLController(KDLRobot &robot)
{
    robot_ = &robot;
}

Eigen::VectorXd KDLController::clampTorque(const Eigen::VectorXd &tau)
{
    Eigen::VectorXd lim(7);
    lim << 160.0, 160.0, 110.0, 110.0, 80.0, 38.0, 38.0;
    return tau.cwiseMax(-lim).cwiseMin(lim);
}

Eigen::VectorXd KDLController::idCntr(KDL::JntArray &_qd,
                                      KDL::JntArray &_dqd,
                                      KDL::JntArray &_ddqd,
                                      double _Kp, double _Kd)
{
    Eigen::VectorXd q = robot_->getJntValues();
    Eigen::VectorXd dq = robot_->getJntVelocities();
    Eigen::VectorXd e = _qd.data - q;
    Eigen::VectorXd de = _dqd.data - dq;

    Eigen::VectorXd tau = robot_->getJsim() * (_ddqd.data + _Kd * de + _Kp * e)
                        + robot_->getCoriolis() + robot_->getGravity();
    return clampTorque(tau);
}

Eigen::VectorXd KDLController::idCntr(const KDL::Frame &desPos,
                                      const KDL::Twist &desVel,
                                      const KDL::Twist &desAcc,
                                      const Eigen::VectorXd &qHome,
                                      double Kpp, double Kpo,
                                      double Kdp, double Kdo,
                                      double Kpn, double Kdn,
                                      double payload_mass)
{
    KDL::Frame curPos = robot_->getEEFrame();
    KDL::Twist curVel = robot_->getEEVelocity();
    Eigen::MatrixXd J = robot_->getEEJacobian().data;
    Eigen::VectorXd Jdot_qdot = robot_->getEEJacDotqDot();

    Vector6d e, edot, xddot_d;
    e.head<3>() = computeLinearError(toEigen(desPos.p), toEigen(curPos.p));
    e.tail<3>() = computeOrientationError(toEigen(desPos.M), toEigen(curPos.M));

    edot.head<3>() = toEigen(desVel.vel) - toEigen(curVel.vel);
    edot.tail<3>() = toEigen(desVel.rot) - toEigen(curVel.rot);

    xddot_d.head<3>() = toEigen(desAcc.vel);
    xddot_d.tail<3>() = toEigen(desAcc.rot);

    Vector6d y;
    y.head<3>() = xddot_d.head<3>() + Kdp * edot.head<3>() + Kpp * e.head<3>();
    y.tail<3>() = xddot_d.tail<3>() + Kdo * edot.tail<3>() + Kpo * e.tail<3>();

    constexpr double lambda = 0.02;
    Matrix6d JJt = J * J.transpose() + (lambda * lambda) * Matrix6d::Identity();
    Eigen::MatrixXd J_pinv = J.transpose() * JJt.inverse();

    Eigen::MatrixXd I = Eigen::MatrixXd::Identity(J.cols(), J.cols());
    Eigen::MatrixXd N = I - J_pinv * J;

    Eigen::VectorXd q = robot_->getJntValues();
    Eigen::VectorXd dq = robot_->getJntVelocities();
    Eigen::VectorXd q_null = qHome;
    q_null(0) = q(0);

    Eigen::VectorXd ddq_task = J_pinv * (y - Jdot_qdot);
    Eigen::VectorXd ddq_null = N * (Kpn * (q_null - q) - Kdn * dq);

    Eigen::VectorXd tau = robot_->getJsim() * (ddq_task + ddq_null)
                        + robot_->getCoriolis() + robot_->getGravity();

    if (payload_mass > 0.0) {
        Vector6d w_payload = Vector6d::Zero();
        w_payload(2) = payload_mass * 9.8066;
        tau += J.transpose() * w_payload;
    }

    return clampTorque(tau);
}
