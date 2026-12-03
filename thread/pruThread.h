#ifndef PRUTHREAD_H
#define PRUTHREAD_H

#include "timer.h"

// Standard Template Library (STL) includes
#include <vector>
#include <atomic>

using namespace std;

class Module;

class pruThread
{

	private:

		pruTimer* 		    TimerPtr;
	
		uint8_t				slice;
		uint32_t 			frequency;

		bool hasThreadPost;		// run updatePost() vector

		vector<Module*> vThread;		// vector containing pointers to Thread modules
		vector<Module*> vThreadPost;		// vector containing pointers to Thread modules that run after the main vector modules
		vector<Module*>::iterator iter;

	public:

		// Shared between cores / interrupt context: core0 (udp_data_callback) and the base
		// thread ISR on core1 use semaphore around the ping-pong buffer swap, the timer ISR
		// sets execute for the servo thread loop. Atomic so every access really goes to
		// memory and the buffer accesses cannot be moved across them, whatever the -O level.
		// Only load/store are used: the Cortex-M0+ has no atomic read-modify-write.
		std::atomic<bool>	semaphore;
		std::atomic<bool>	execute;

		pruThread(uint8_t slice, uint32_t frequency);

		void registerModule(Module *module);
		void registerModulePost(Module *module);
		void startThread(void);
        void stopThread(void);
		void run(void);
};

#endif

