#ifndef SYSLOG_RECEIVER_CLOSE_H
#define SYSLOG_RECEIVER_CLOSE_H

// What one read of the connection brought.
enum class Received { Data, Nothing, EndOfStream, Failure };

// True when the receiver closes the connection and no reset comes with it. A receiver that closes
// without reading answers with a reset, which can arrive just after the close. Once a read has
// reached the end of the stream, lwIP closes the connection in full and that reset is lost. So every
// read is held back first, and a reset that has arrived by then comes out of the read itself.
template <typename WaitToRead, typename HoldBack, typename Receive>
bool closesWithoutReset(WaitToRead waitToRead, HoldBack holdBack, Receive receive) {
    Received received;
    do {
        if (!waitToRead())
            return false;
        holdBack();
        received = receive();
    } while (received == Received::Data || received == Received::Nothing);
    return received == Received::EndOfStream;
}

#endif // SYSLOG_RECEIVER_CLOSE_H
