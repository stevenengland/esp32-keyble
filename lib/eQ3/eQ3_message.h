#ifndef DOOR_OPENER_EQ3MESSAGE_H
#define DOOR_OPENER_EQ3MESSAGE_H

#include <time.h>
#include "eQ3_constants.h"

using std::string;

class eQ3Message {
public:
    static const char FRAGMENT_ACK = 0x00;

    class MessageFragment {
    public:
        std::string data;
        char getStatusByte();
        int getRemainingFragmentCount();
        bool isFirst();
        bool isLast();
        bool isComplete();
        char getType();
        std::string getData();
        time_t timeSent;
        bool sent = false;
        // The type of the lock's message that completes this queued fragment: FRAGMENT_ACK
        // for a fragment with more behind it, the answer to the request for its last one.
        char awaitedType = FRAGMENT_ACK;
    };

    class Message {
    public:
        char id;
        std::string data;
        Message(std::string data = "");
        virtual ~Message() = default;
        virtual std::string encode(ClientState *state);
        bool isSecure();
        static bool isTypeSecure(char type);
        virtual void decode();
        // The type of the lock's message that answers this request.
        virtual char answerType() const;
    };

    class Connection_Info_Message : public Message {
    public:
        Connection_Info_Message();
        char getUserId();
        std::string getRemoteSessionNonce();
        char getBootloaderVersion();
        char getAppVersion();
    };

    class Status_Changed_Message : public Message {
    public:
        Status_Changed_Message();
    };

    class Status_Info_Message : public Message {
    public:
        Status_Info_Message();
        int getLockStatus();
        int getUserRightType();
    };

    class StatusRequestMessage : public Message {
    public:
        StatusRequestMessage();
        std::string encode(ClientState *state) override;
        char answerType() const override;
    };

    class Connection_Close_Message : public Message {
    public:
        Connection_Close_Message();
    };

    class Connection_Request_Message : public Message {
    public:
        Connection_Request_Message();
        std::string encode(ClientState *state) override;
        char answerType() const override;
    };

    class CommandMessage : public Message {
    public:
        char command;
        CommandMessage(char command);
        std::string encode(ClientState *state) override;
        char answerType() const override;
    };

    class AnswerWithoutSecurityMessage : public Message {
    public:
        AnswerWithoutSecurityMessage();
    };

    class AnswerWithSecurityMessage : public Message {
    public:
        AnswerWithSecurityMessage();
        bool getA();
        bool getB();
    };

    class PairingRequestMessage : public Message {
    public:
        PairingRequestMessage();
        std::string encode(ClientState *state) override;
        char answerType() const override;
    };

    // The complete 16-byte fragment that acknowledges the fragment with the given status byte.
    class FragmentAckMessage : public MessageFragment {
    public:
        FragmentAckMessage(char fragment_id);
    };
};

#endif //DOOR_OPENER_EQ3MESSAGE_H
