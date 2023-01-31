/******************************************************************
general definition for CANBUS protocol

Features:
- general definition
- xxx

Written by Xinjue Zou, xinjue.zou@outlook.com

GNU General Public License, check LICENSE for more information.
All text above must be included in any redistribution.

Changelog:
2022-12-29: Initial version
2023-01-08: extended with kinds of commands
2023-01-09: multiple feedback params support
2023-xx-xx: xxx
******************************************************************/
#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include <any>
#include <typeindex>
#include <algorithm>
#include <yaml-cpp/yaml.h>

struct OperatingParams
{
    OperatingParams() = default;
    std::map<std::string, int64_t> params_map_;
};

class Protocol
{
public:
    const char* VERSION = "WHI generic protocol 00.11";

public:
    struct Condition
    {
        Condition() = default;
        int8_t target_{ 0 };
        std::shared_ptr<uint8_t> less_{ nullptr };
        std::shared_ptr<uint8_t> equal_{ nullptr };
        std::shared_ptr<uint8_t> great_{ nullptr };
    };

    struct Shift
    {
        Shift() = default;
        enum { SHIFT_LEFT = 0, SHIFT_RIGHT };
        uint8_t bits_{ 0 };
        uint8_t dir_{ SHIFT_LEFT };
    };

    class StaticCommand
    {
    public:
        StaticCommand() = default;
        ~StaticCommand() = default;

    public:
        std::string name_;
        std::vector<uint8_t> data_;
        uint32_t base_addr_{ 0 };
        bool is_absolute_base_{ false };
        std::map<std::string, uint8_t> variables_map_;
        uint16_t delay_{ 0 };
    };

    class CommandByte
    {
    public:
        CommandByte() = default;
        ~CommandByte() = default;

    public:
        std::any source_;
        std::shared_ptr<Condition> cond_{ nullptr };
        std::shared_ptr<Shift> shift_{ nullptr };
        bool is_absolute_{ false };
    };

    class FeebackByte
    {
    public:
        FeebackByte() = default;
        ~FeebackByte() = default;

    public:
        uint8_t index_{ 0 };
        Shift shift_;
    };

    class FeedbackParam
    {
    public:
        FeedbackParam() = default;
        ~FeedbackParam() = default;

    public:
        uint32_t base_addr_{ 0 };
        bool is_absolute_base_{ false };
        std::vector<FeebackByte> bytes_;
        double multiplier_{ 1.0 };
        double additioner_{ 0.0 };
    };

    enum Type { FRAME_DATA = 0, FRAME_REMOTE, FRAME_NONE };

public:
	Protocol() = default;
	~Protocol() = default;

public:
    using StaticCommandList = std::vector<StaticCommand>;
    using StaticCommandMap = std::map<std::string, StaticCommand>;
    using CommandPair = std::pair<uint32_t, std::array<CommandByte, 8>>;
    using FeedbackMap = std::map<std::string, FeedbackParam>;

public:
    void parseProtocol(const std::string& ProtocolConfig)
    {
        try
        {
            YAML::Node node = YAML::LoadFile(ProtocolConfig);

            // init commands
            loadStaticCommandsList(node, "init_commands", init_commands_list_);

            // deativate commands
            loadStaticCommandsList(node, "deactivate_commands", deactivate_commands_list_);

            // static commands
            if (node["static_commands"])
            {
                static_commands_map_ = std::make_unique<StaticCommandMap>();

                const auto& commands = node["static_commands"];
                for (const auto& command : commands)
                {
                    std::string name = command["param"].as<std::string>();
                    static_commands_map_->emplace(name, StaticCommand());
                    static_commands_map_->at(name).name_ = name;
                    for (const auto& it : command["data"])
                    {
                        static_commands_map_->at(name).data_.push_back(uint8_t(it.as<int>()));
                    }
                    static_commands_map_->at(name).base_addr_ = command["base_addr"].as<uint32_t>();
                    static_commands_map_->at(name).is_absolute_base_ = command["absolute_base"].as<bool>();
                    const auto& variables = command["variables"];
                    if (variables)
                    {
                        for (const auto& it : variables)
                        {
                            static_commands_map_->at(name).variables_map_.emplace(
                                std::make_pair(it.second.as<std::string>(), uint8_t(it.first.as<int>())));
                        }
                    }
                    const auto& delay = command["delay"];
                    if (delay)
                    {
                        static_commands_map_->at(name).delay_ = uint8_t(1000 * delay.as<int>());
                    }
                }
            }

            // command
            if (node["command"])
            {
                command_pair_ = std::make_unique<CommandPair>();
                command_pair_->first = node["base_addr_command"] ? node["base_addr_command"].as<uint32_t>() : 0x00;

                const auto& command = node["command"];
                for (const auto& data : command)
                {
                    int index = data["byte"].as<int>();
                    try
                    {
                        command_pair_->second[index].source_ = uint8_t(data["source"].as<int>());
#ifdef DEBUG
                        std::cout << "index " << index << " source is " <<
                            std::to_string(std::any_cast<uint8_t>(command_pair_->second[index].source_)) <<
                            " with type " << command_pair_->second[index].source_.type().name() << std::endl;
#endif
                    }
                    catch (const std::exception& e)
                    {
                        command_pair_->second[index].source_ = data["source"].as<std::string>();
#ifdef DEBUG
                        std::cout << "index " << index << " source is " <<
                            std::any_cast<std::string>(command_pair_->second[index].source_) <<
                            " with type" << command_pair_->second[index].source_.type().name() << std::endl;
#endif
                    }
                    const auto& cond = data["condition"];
                    if (cond)
                    {
                        command_pair_->second[index].cond_ = std::make_shared<Condition>();
                        command_pair_->second[index].cond_->target_ = int8_t(cond["target"].as<int>());
#ifdef DEBUG
                        std::cout << "index " << index << " with cond target " <<
                            std::to_string(command_pair_->second[index].cond_->target_) << std::endl;
#endif
                        const auto& less = cond["less"];
                        if (less)
                        {
                            command_pair_->second[index].cond_->less_ = std::make_shared<uint8_t>(uint8_t(less.as<int>()));
#ifdef DEBUG
                            std::cout << "index " << index << " with cond less " <<
                                std::to_string(*command_pair_->second[index].cond_->less_) << std::endl;
#endif
                        }
                        const auto& equal = cond["equal"];
                        if (equal)
                        {
                            command_pair_->second[index].cond_->equal_ = std::make_shared<uint8_t>(uint8_t(equal.as<int>()));
#ifdef DEBUG
                            std::cout << "index " << index << " with cond equal " <<
                                std::to_string(*command_pair_->second[index].cond_->equal_) << std::endl;
#endif
                        }
                        const auto& great = cond["great"];
                        if (great)
                        {
                            command_pair_->second[index].cond_->great_ = std::make_shared<uint8_t>(uint8_t(great.as<int>()));
#ifdef DEBUG
                            std::cout << "index " << index << " with cond great " <<
                                std::to_string(*command_pair_->second[index].cond_->great_) << std::endl;
#endif
                        }
                    }
                    const auto& shift = data["shift"];
                    if (shift)
                    {
                        command_pair_->second[index].shift_ = std::make_shared<Shift>();
                        command_pair_->second[index].shift_->bits_ = uint8_t(shift["bits"].as<int>());
                        command_pair_->second[index].shift_->dir_ =
                            shift["dir"].as<std::string>() == "left" ? Shift::SHIFT_LEFT : Shift::SHIFT_RIGHT;
#ifdef DEBUG
                        std::cout << "index " << index << " with " <<
                            (command_pair_->second[index].shift_->dir_ == Shift::SHIFT_LEFT ? "left" : "right") <<
                            " shift bits " << std::to_string(command_pair_->second[index].shift_->bits_) << std::endl;
#endif
                    }
                    const auto& absolute = data["absolute_value"];
                    if (absolute)
                    {
                        command_pair_->second[index].is_absolute_ = absolute.as<bool>();
                    }
                }
            }

            // feedback
            if (node["feedback"])
            {
                feedback_map_ = std::make_unique<FeedbackMap>();

                const auto& feedback = node["feedback"];
                for (const auto& param : feedback)
                {
                    auto name = param["param"].as<std::string>();
                    feedback_map_->emplace(std::make_pair(name, FeedbackParam()));

                    feedback_map_->at(name).base_addr_ = param["base_addr"].as<uint32_t>();
                    feedback_map_->at(name).is_absolute_base_ = param["absolute_base"].as<bool>();

                    const auto& multiplier = param["multiplier"];
                    if (multiplier)
                    {
                        feedback_map_->at(name).multiplier_ = multiplier.as<double>();
                    }
                    const auto& additioner = param["additioner"];
                    if (additioner)
                    {
                        feedback_map_->at(name).additioner_ = additioner.as<double>();
                    }

                    auto bytes = param["bytes"];
                    for (const auto& it : bytes)
                    {
                        FeebackByte feed;
                        feed.index_ = uint8_t(it.first.as<int>());
                        feed.shift_.bits_ = uint8_t(it.second.as<int>());
                        feedback_map_->at(name).bytes_.push_back(feed);
                    }
                    // sort bytes with ascending order for determining the sign of bit shift
                    std::sort(feedback_map_->at(name).bytes_.begin(), feedback_map_->at(name).bytes_.end(),
                        [](const FeebackByte& A, const FeebackByte& B)
                        {
                            return A.shift_.bits_ < B.shift_.bits_;
                        });
                }
#ifdef DEBUG
                for (const auto& param : feedback_map_)
                {
                    std::cout << "feedback param " << param.first << " with bit index ";
                    for (const auto& bit : param.second)
                    {
                        std::cout << std::to_string(bit.index_) << " shift " <<
                            (bit.shift_.dir_ == Shift::SHIFT_LEFT ? "left " : "right ") <<
                            std::to_string(bit.shift_.bits_) << " bits" << std::endl;
                    }
                }
#endif
            }
        }
        catch (const std::exception& e)
        {
            std::cout << "failed to load protocol config file " << ProtocolConfig << std::endl;
        }
    }

    int composeCommand(const OperatingParams& Params, std::array<uint8_t, 8>& Data)
    {
        if (command_pair_)
        {
            int frameType = FRAME_DATA;

            for (size_t i = 0; i < command_pair_->second.size(); ++i)
            {
                try
                {
                    Data[i] = std::any_cast<uint8_t>(command_pair_->second[i].source_);
                }
                catch (const std::bad_any_cast& e)
                {
                    if (std::type_index(command_pair_->second[i].source_.type()) != std::type_index(typeid(void)))
                    {
                        std::string obj = std::any_cast<std::string>(command_pair_->second[i].source_);
                        if (command_pair_->second[i].cond_)
                        {
                            if (auto search = Params.params_map_.find(obj); search != Params.params_map_.end())
                            {
                                if (search->second < command_pair_->second[i].cond_->target_)
                                {
                                    if (command_pair_->second[i].cond_->less_)
                                    {
                                        Data[i] = *command_pair_->second[i].cond_->less_;
                                    }
                                }
                                else if (search->second > command_pair_->second[i].cond_->target_)
                                {
                                    if (command_pair_->second[i].cond_->great_)
                                    {
                                        Data[i] = *command_pair_->second[i].cond_->great_;
                                    }
                                }
                                else
                                {
                                    if (command_pair_->second[i].cond_->equal_)
                                    {
                                        Data[i] = *command_pair_->second[i].cond_->equal_;
                                    }
                                }
                            }
                        }
                        else if (command_pair_->second[i].shift_)
                        {
                            if (auto search = Params.params_map_.find(obj); search != Params.params_map_.end())
                            {
                                auto value = command_pair_->second[i].is_absolute_ ? abs(search->second) : search->second;
                                Data[i] = command_pair_->second[i].shift_->dir_ == Shift::SHIFT_LEFT ?
                                    uint8_t(value << command_pair_->second[i].shift_->bits_) :
                                    uint8_t(value >> command_pair_->second[i].shift_->bits_);
                            }
                        }
                        else
                        {
                            auto search = Params.params_map_.find(obj);
                            if (search != Params.params_map_.end())
                            {
                                Data[i] = uint8_t(search->second);
                            }
                            else
                            {
                                // it is a RTR frame
                                Data[i] = uint8_t('R');
                                frameType = FRAME_REMOTE;
                            }
                        }
                    }
                }
            }

            return frameType;
        }
        else
        {
            return FRAME_NONE;
        }
    }

    static uint8_t getCommandSize(const std::array<CommandByte, 8>& Command)
    {
        uint8_t size = 0;
        for (const auto& it : Command)
        {
            if (std::type_index(it.source_.type()) != std::type_index(typeid(void)))
            {
                ++size;
            }
        }
        return size;
    }

protected:
    static void loadStaticCommandsList(const YAML::Node& Node, const std::string& Key,
        std::unique_ptr<StaticCommandList>& List)
    {
        if (Node[Key])
        {
            List = std::make_unique<StaticCommandList>();

            const auto& commands = Node[Key];
            for (const auto& command : commands)
            {
                List->push_back(StaticCommand());
                List->back().name_ = command["param"].as<std::string>();
                for (const auto& it : command["data"])
                {
                    List->back().data_.push_back(uint8_t(it.as<int>()));
                }
                List->back().base_addr_ = command["base_addr"].as<uint32_t>();
                List->back().is_absolute_base_ = command["absolute_base"].as<bool>();
                const auto& variables = command["variables"];
                if (variables)
                {
                    for (const auto& it : variables)
                    {
                        List->back().variables_map_.emplace(
                            std::make_pair(it.second.as<std::string>(), uint8_t(it.first.as<int>())));
                    }
                }
                const auto& delay = command["delay"];
                if (delay)
                {
                    List->back().delay_ = uint8_t(1000 * delay.as<int>());
                }
            }
        }
    }

public:
    std::unique_ptr<StaticCommandList> init_commands_list_{ nullptr };
    std::unique_ptr<StaticCommandList> deactivate_commands_list_{ nullptr };
    std::unique_ptr<StaticCommandMap> static_commands_map_{ nullptr };
    std::unique_ptr<CommandPair> command_pair_{ nullptr };
    std::unique_ptr<FeedbackMap> feedback_map_{ nullptr };
};
