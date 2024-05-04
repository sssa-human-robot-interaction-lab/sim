#ifndef SIM_UTILS_HPP
#define SIM_UTILS_HPP

#include <time.h>
#include <chrono>
#include <unistd.h>

void nsleep(struct timespec* deadline, unsigned int nsec, unsigned int nsec_busy_wait = 0)
{

#define NANO 1000000000
#define MICRO 1000000

  deadline->tv_nsec += nsec - nsec_busy_wait;

  if(deadline->tv_nsec >= NANO) 
  {
      deadline->tv_nsec -= NANO;
      deadline->tv_sec++;
  }

  clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, deadline, NULL);

  if (nsec_busy_wait == 0)
  {
    return;
  }

  deadline->tv_nsec += nsec_busy_wait;

  if (deadline->tv_nsec >= NANO) 
  {
    deadline->tv_nsec -= NANO;
    deadline->tv_sec++;
  }

  struct timespec now;
  while (true)
  {
    clock_gettime(CLOCK_MONOTONIC, &now);
    if (now.tv_sec >= deadline->tv_sec)
    {
      break;
    }
    else if (now.tv_sec == deadline->tv_sec && now.tv_nsec >= deadline->tv_nsec)
    {
      break;
    }
    usleep(10);
  }
  
}

#endif