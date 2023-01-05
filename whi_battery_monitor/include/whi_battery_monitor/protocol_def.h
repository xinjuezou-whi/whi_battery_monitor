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
2022-xx-xx: xxx
******************************************************************/
#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <any>
#include <typeindex>
#include <yaml-cpp/yaml.h>

struct OperatingParams
{
    OperatingParams() = default;
    std::map<std::string, int32_t> params_map_;
};

class Protocol
{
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
        uint8_t dir_{};
    };

    class CommandBit
    {
    public:
        CommandBit() = default;
        ~CommandBit() = default;

    public:
        std::any source_;
        std::shared_ptr<Condition> cond_{ nullptr };
        std::shared_ptr<Shift> shift_{ nullptr };
    };

    class FeebackBit
    {
    public:
        FeebackBit() = default;
        ~FeebackBit() = default;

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
        std::vector<FeebackBit> bits_;
        double multiplier_{ 1.0 };
    };

    enum Type { FRAME_DATA = 0, FRAME_REMOTE, FRAME_NONE };

public:
	Protocol() = default;
	~Protocol() = default;

public:
    void parseProtocol(const std::string& ProtocolConfig)
    {
        try
        {
            YAML::Node node = YAML::LoadFile(ProtocolConfig);

            // command
            if (node["command"])
            {
                command_pair_ = std::make_unique<CommandPair>();
                command_pair_->first = node["base_addr_command"] ? node["base_addr_command"].as<uint32_t>() : 0x00;

                const auto& command = node["command"];
                for (const auto& data : command)
                {
                    int index = data["bit"].as<int>();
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
                }
            }

            // feedback
            if (node["feedback"])
            {
                feedback_pair_ = std::make_unique<FeedbackPair>();

                feedback_pair_->first = node["base_addr_feedback"] ? node["base_addr_feedback"].as<uint32_t>() : 0x00;

                const auto& feedback = node["feedback"];
                for (const auto& param : feedback)
                {
                    auto name = param["param"].as<std::string>();
                    feedback_pair_->second.emplace(std::make_pair(name, FeedbackParam()));

                    const auto& multiplier = param["multiplier"];
                    if (multiplier)
                    {
                        feedback_pair_->second[name].multiplier_ = multiplier.as<double>();
                    }

                    auto bits = param["bits"];
                    auto dir = param["shift_dir"].as<std::string>() == "left" ? Shift::SHIFT_LEFT : Shift::SHIFT_RIGHT;
                    for (const auto& it : bits)
                    {
                        FeebackBit feed;
                        feed.index_ = uint8_t(it.first.as<int>());
                        feed.shift_.dir_ = dir;
                        feed.shift_.bits_ = uint8_t(it.second.as<int>());
                        feedback_pair_->second[name].bits_.push_back(feed);
                    }
                }
#ifdef DEBUG
                std::cout << "feedback base addr " << std::to_string(feedback_pair_->first) << std::endl;
                for (const auto& param : feedback_pair_->second)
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
                                Data[i] = command_pair_->second[i].shift_->dir_ == Shift::SHIFT_LEFT ?
                                    uint8_t(search->second << command_pair_->second[i].shift_->bits_) :
                                    uint8_t(search->second >> command_pair_->second[i].shift_->bits_);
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

    static uint8_t getCommandSize(const std::array<CommandBit, 8>& Command)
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

public:
    using CommandPair = std::pair<uint32_t, std::array<CommandBit, 8>>;
    using FeedbackPair = std::pair<uint32_t, std::map<std::string, FeedbackParam>>;
    std::unique_ptr<CommandPair> command_pair_{ nullptr };
    std::unique_ptr<FeedbackPair> feedback_pair_{ nullptr };
};
