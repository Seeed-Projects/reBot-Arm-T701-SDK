#include "robot.h"
#include "parse_robot_params.h"
#include <limits>
#include <set>
#include <stdexcept>



Robot::Robot()
{
    init(parse_robot_params("../robot_param/robot_config.yaml"));
}


Robot::Robot(const std::string& config_path)
{
    init(parse_robot_params(config_path));
}


void Robot::init(const RobotParams& robot_params)
{
    if (robot_params.can_port_num < 0 ||
        static_cast<size_t>(robot_params.can_port_num) != robot_params.can_ports.size())
    {
        throw std::invalid_argument("canport_num does not match configured ports");
    }

    // Validate all IDs before opening any serial port or narrowing to uint8_t.
    std::set<int> port_ids;
    for (const auto& port_params : robot_params.can_ports)
    {
        if (port_params.can_port_id < 1 ||
            port_params.can_port_id > std::numeric_limits<uint8_t>::max())
        {
            throw std::invalid_argument("canport_id must be in [1, 255]");
        }
        if (!port_ids.insert(port_params.can_port_id).second)
        {
            throw std::invalid_argument("duplicate canport_id in robot configuration");
        }
    }

    for (size_t i = 0; i < robot_params.can_ports.size(); i++)
    {
        const auto& port_params = robot_params.can_ports[i];

        std::map<uint8_t, std::string> map_id_name;
        for (const auto& motor_param : port_params.motors)
        {
            map_id_name.insert({static_cast<uint8_t>(motor_param.id), motor_param.name});
        }

        can_ports.emplace_back(new CanPort(static_cast<uint8_t>(port_params.can_port_id), map_id_name));

        for (size_t j = 0; j < port_params.motors.size(); j++)
        {
            motors.push_back(Motor(can_ports[i].get(), static_cast<uint8_t>(port_params.motors[j].id)));
        }
    }

    PRINT_INFO_G("robot name: %s", robot_params.robot_name.c_str());
}


Robot::~Robot()
{

}


CanPort *Robot::get_can_port(uint8_t can_port_id)
{
    for (const auto& can_port : can_ports)
    {
        if (can_port && can_port->get_can_port_id() == can_port_id)
        {
            return can_port.get();
        }
    }
    PRINT_ERROR("can_port_id err: %d is not configured for this robot", can_port_id);
    return nullptr;
}


void Robot::position(uint8_t can_port_id, uint8_t id, float pos)
{
    CanPort *can_port = get_can_port(can_port_id);
    if (can_port == nullptr)
    {
        return;
    }
    can_port->position(id, pos);
}


void Robot::velocity(uint8_t can_port_id, uint8_t id, float vel)
{
    CanPort *can_port = get_can_port(can_port_id);
    if (can_port == nullptr)
    {
        return;
    }
    can_port->velocity(id, vel);
}


void Robot::torque(uint8_t can_port_id, uint8_t id, float tqe)
{
    CanPort *can_port = get_can_port(can_port_id);
    if (can_port == nullptr)
    {
        return;
    }
    can_port->torque(id, tqe);
}


void Robot::vel_acc(uint8_t can_port_id, uint8_t id, float vel, float acc)
{
    CanPort *can_port = get_can_port(can_port_id);
    if (can_port == nullptr)
    {
        return;
    }
    can_port->vel_acc(id, vel, acc);
}


void Robot::pos_vel_acc(uint8_t can_port_id, uint8_t id, float pos, float vel, float acc)
{
    CanPort *can_port = get_can_port(can_port_id);
    if (can_port == nullptr)
    {
        return;
    }
    can_port->pos_vel_acc(id, pos, vel, acc);
}


void Robot::pos_vel_MAXtqe(uint8_t can_port_id, uint8_t id, float pos, float vel, float max_tqe)
{
    CanPort *can_port = get_can_port(can_port_id);
    if (can_port == nullptr)
    {
        return;
    }
    can_port->pos_vel_MAXtqe(id, pos, vel, max_tqe);
}


void Robot::pos_vel_tqe_kp_kd(uint8_t can_port_id, uint8_t id, float pos, float vel, float tqe, float kp, float kd)
{
    CanPort *can_port = get_can_port(can_port_id);
    if (can_port == nullptr)
    {
        return;
    }
    can_port->pos_vel_tqe_kp_kd(id, pos, vel, tqe, kp, kd);
}


void Robot::stop()
{
    for (auto& can_port : can_ports)
    {
        can_port->stop();
    }
}


void Robot::stop(uint8_t can_port_id, uint8_t id)
{
    CanPort *can_port = get_can_port(can_port_id);
    if (can_port == nullptr)
    {
        return;
    }
    can_port->stop(id);
}


void Robot::brake()
{
    for (auto& can_port : can_ports)
    {
        can_port->brake();
    }
}


void Robot::brake(uint8_t can_port_id, uint8_t id)
{
    CanPort *can_port = get_can_port(can_port_id);
    if (can_port == nullptr)
    {
        return;
    }
    can_port->brake(id);
}


void Robot::reset()
{
    for (auto& can_port : can_ports)
    {
        can_port->reset();
    }
}


void Robot::reset(uint8_t can_port_id, uint8_t id)
{
    CanPort *can_port = get_can_port(can_port_id);
    if (can_port == nullptr)
    {
        return;
    }
    can_port->reset(id);
}


void Robot::request_motor_state()
{
    for (auto& can_port : can_ports)
    {
        can_port->request_motor_state();
    }
}


uint8_t Robot::motor_zero_pos_reset()
{
    uint8_t result = 0;

    for (auto& can_port : can_ports)
    {
        if (can_port->motor_zero_pos_reset() != 0)
        {
            result = 1;
        }
    }

    return result;
}


motor_state_t *Robot::get_motor_state(uint8_t can_port_id, uint8_t id)
{
    CanPort *can_port = get_can_port(can_port_id);
    if (can_port == nullptr)
    {
        return nullptr;
    }
    return can_port->get_motor_state(id);
}


void Robot::send()
{
    for (auto& can_port : can_ports)
    {
        can_port->send();
    }
}


fdcan_state_s *Robot::get_can_port_state(uint8_t can_port_id)
{
    CanPort *can_port = get_can_port(can_port_id);
    if (can_port == nullptr)
    {
        return nullptr;
    }
    return can_port->get_can_port_state();
}
