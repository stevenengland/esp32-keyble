#ifndef SYSLOG_RECEIVER_CLOSE_H
#define SYSLOG_RECEIVER_CLOSE_H

#include <cstdint>

// How long each read is held back, for a reset that comes right behind a close.
const uint32_t LATE_RESET_WAIT_MS = 50;

// What one read of the connection brought.
enum class Received { Data, Nothing, EndOfStream, Failure };

// Called when the whole batch is written. True when the receiver answers the close of the sending side
// with its own close, and no reset comes with it. A close that came before says nothing about the
// batch. A receiver that closes without reading answers with a reset, which can arrive just after the
// close. Once a read has reached the end of the stream, lwIP closes the connection in full and that
// reset is lost. So every read behind the close is held back first, and a reset that has arrived by then
// comes out of the read itself. When the time left is too short to hold a read back in full, the close
// stays unconfirmed.
template <typename CloseSendingSide, typename WaitToRead, typename TimeLeftMs, typename Pause, typename Receive>
bool closesWithoutReset(CloseSendingSide closeSendingSide, WaitToRead waitToRead, TimeLeftMs timeLeftMs, Pause pause,
                        Receive receive) {
    Received received = receive();
    if (received == Received::EndOfStream || received == Received::Failure || !closeSendingSide())
        return false;
    do {
        if (!waitToRead() || timeLeftMs() < LATE_RESET_WAIT_MS)
            return false;
        pause(LATE_RESET_WAIT_MS);
        received = receive();
    } while (received == Received::Data || received == Received::Nothing);
    return received == Received::EndOfStream;
}

#endif // SYSLOG_RECEIVER_CLOSE_H
