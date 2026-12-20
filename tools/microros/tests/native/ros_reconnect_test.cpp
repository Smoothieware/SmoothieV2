#include "RosReconnectSchedule.h"
#include <cstdint>

// Catch immediate retry loops, skipped backoff steps, premature reset and
// wrapping a deadline into the past. Expectations are hand-calculated.
int main()
{
    RosReconnectSchedule schedule(51); // deterministic jitter is zero
    if(!schedule.ready(100)) return 1;
    schedule.failed(100);
    if(schedule.ready(349) || !schedule.ready(350)) return 2;
    schedule.failed(350);
    if(schedule.ready(849) || !schedule.ready(850)) return 3;
    schedule.failed(850);
    if(schedule.ready(1849) || !schedule.ready(1850)) return 4;
    schedule.failed(1850);
    if(schedule.ready(3849) || !schedule.ready(3850)) return 5;
    schedule.failed(3850);
    if(schedule.ready(8849) || !schedule.ready(8850)) return 6;
    schedule.failed(8850);
    if(schedule.ready(13849) || !schedule.ready(13850)) return 7;
    schedule.connected(13850);
    if(schedule.ready(43849)) return 13;
    schedule.disconnected(43849); // less than 30 seconds: preserve cap
    if(schedule.ready(48848) || !schedule.ready(48849)) return 8;
    schedule.connected(48849);
    schedule.disconnected(78849); // exactly 30 seconds: initial delay
    if(schedule.ready(79098) || !schedule.ready(79099)) return 9;
    RosReconnectSchedule jitter(50);
    jitter.failed(1000);
    if(jitter.ready(1299) || !jitter.ready(1300)) return 10;
    RosReconnectSchedule overflow(51);
    overflow.failed(UINT64_MAX - 100);
    if(overflow.ready(UINT64_MAX - 1) || !overflow.ready(UINT64_MAX)) return 11;
    // A regressing observation cannot underflow elapsed time into stability.
    schedule.connected(90000);
    schedule.disconnected(89999);
    if(schedule.ready(90498) || !schedule.ready(90499)) return 12;
    return 0;
}
