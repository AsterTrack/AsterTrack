/**
 * Crash Handler for AsterTrack
 * Author: Seneral
 * License: MIT
 *
 * Combination of:
 *
 * CrashCatch - A simple cross-platform crash handler
 * Version 1.4.0
 * Author: Keith Pottratz
 * Email: keithpotz@gmail.com
 * License: MIT
 * https://github.com/keithpotz/CrashCatch
 *
 * handlecrash.h
 * Author: Angelo Geels
 * License: MIT
 * https://github.com/Crackshell/handlecrash.h
 */

#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <cinttypes>
#include <signal.h>
#include <execinfo.h>
#include <unistd.h>
#include <cxxabi.h>
#include <cstring>
#include <sys/wait.h>
#include <sys/stat.h>
#include <sys/prctl.h>
#include <sys/syscall.h>
#include <ucontext.h>
#include <vector>
#ifdef USE_LIBBACKTRACE
#include <backtrace.h>
#endif

static std::vector<char> DemangleBuf;
static std::vector<char> ReportBuf;
static std::vector<uint8_t> CrashAltStack;

// External
void CrashHandler(int signal, const char *reportBuf, int reportLen);

static const char* GetSignal(int signum)
{
	switch(signum)
	{
		case SIGILL:
			return "SIGILL";
		case SIGBUS:
			return "SIGBUS";
		case SIGFPE:
			return "SIGFPE";
		case SIGSEGV:
			return "SIGSEGV";
		case SIGPIPE:
			return "SIGPIPE";
		case SIGABRT:
			return "SIGABRT";
		default:
			return "UNKNOWN";
	}
}

struct ReportState
{
	int   length;
	int   frameNum;
};

static void backtrace_error(void *data, const char *msg, int errnum)
{
	(void)data; (void)msg; (void)errnum;
}

static bool demangleCXX(const char **symbol)
{
	if (!symbol || !*symbol) return false;
	size_t size = DemangleBuf.capacity();
	int status = 0;
	char *demangled = abi::__cxa_demangle(*symbol, DemangleBuf.data(), &size, &status);
	if (status != 0 || !demangled) return false;
	*symbol = demangled;
	return true;
}

static int backtrace_callback(void *data, uintptr_t pc, const char *filename, int lineno, const char *function)
{
	ReportState &report = *(struct ReportState *)data;

	if (!filename)
	{ // No debug symbols (e.g. in system library), use fallback
		return 1;
	}

	const char* display = function;
	demangleCXX(&display);

	int written;
	if (filename && lineno > 0)
		written = snprintf(ReportBuf.data() + report.length, ReportBuf.capacity() - report.length - 1,
			"[%d]:\t0x%08" PRIXPTR "\t%s (%s:%d)", report.frameNum, pc, display, filename, lineno);
	else
		written = snprintf(ReportBuf.data() + report.length, ReportBuf.capacity() - report.length - 1,
			"[%d]:\t0x%08" PRIXPTR "\t%s", report.frameNum, pc, display? display : "??");
	report.length += written;
	ReportBuf[report.length] = '\0';
	report.length++; // Include termination
	report.frameNum++;
	return 0;
}

void SignalHandler(int signum, siginfo_t *siginfo, void *context)
{
	int thread_id = syscall(SYS_gettid);
	char thread_name[16] = { 0 };
	prctl(PR_GET_NAME, thread_name);

	ReportState report = { 0, 0 };
	report.length += snprintf(ReportBuf.data()+report.length, ReportBuf.capacity()-report.length,
		"Thread %s crashed with signal %s (%d):", thread_name, GetSignal(signum), signum);
	report.length++; // Include termination
	report.length += snprintf(ReportBuf.data()+report.length, ReportBuf.capacity()-report.length,
		"Fault Address: 0x%08" PRIXPTR "", (uintptr_t)siginfo->si_addr);
	report.length++; // Include termination

#ifdef USE_LIBBACKTRACE
	struct backtrace_state *btState = backtrace_create_state(nullptr, false, backtrace_error, nullptr);
	//backtrace_full(btState, 1, backtrace_callback, backtrace_error, &report); // Lacking symbols from system libraries
#endif

	void* stackBuffer[32];
	int size = backtrace(stackBuffer, 32);
	char** symbols = backtrace_symbols(stackBuffer, size);
	int skip = 1; // SignalHandler
	for (int i = skip; i < size; i++)
	{
#ifdef USE_LIBBACKTRACE
		// If PC was in a binary with DWARF data, this will resolve even line numbers, else fall back to backtrace_symbols
		if (backtrace_pcinfo(btState, (uintptr_t)stackBuffer[i], backtrace_callback, backtrace_error, &report) == 0)
			continue;
#endif

		report.length += snprintf(ReportBuf.data()+report.length, ReportBuf.capacity()-report.length,
			"[%d]:\t0x%08" PRIXPTR "\t", i-skip, (uintptr_t)stackBuffer[i]);
		report.frameNum++;

		// Extract mangled name: between '(' and '+'
		char *symbol = symbols[i];
		char *parenOpen = strchr(symbol, '(');
		char *plusSign = parenOpen? strchr(parenOpen, '+') : NULL;
		if (parenOpen && plusSign && plusSign > parenOpen + 1)
		{
			*plusSign = '\0'; // Delimit middle segment, to use it as mangled
			const char* display = parenOpen+1;
			bool demangled = demangleCXX(&display);
			*plusSign = '('; // Restore trailing segment for printing, middle segment is not used anymore
			if (demangled)
			{
				report.length += snprintf(ReportBuf.data()+report.length, ReportBuf.capacity()-report.length,
					"%s%s", display, plusSign);
				report.length++; // Include termination
				continue;
			}
		}
		// Fall back to mangled symbol
		report.length += snprintf(ReportBuf.data()+report.length, ReportBuf.capacity()-report.length,
			"%s", symbol);
		report.length++; // Include termination
	}

	CrashHandler(signum, ReportBuf.data(), report.length);

	// Re-raise signal for default handling
	struct sigaction sa;
	sa.sa_handler = SIG_DFL;
	sigemptyset(&sa.sa_mask);
	sa.sa_flags = 0;
	sigaction(signum, &sa, 0);
	raise(signum);
}

bool EnableCrashHandler()
{
	DemangleBuf.resize(512);
	ReportBuf.resize(32*300);
	CrashAltStack.resize(MINSIGSTKSZ + 1000);
	stack_t ss;
	ss.ss_sp = CrashAltStack.data();
	ss.ss_size = CrashAltStack.size();
	ss.ss_flags = 0;
	if (sigaltstack(&ss, 0) != 0)
		printf("Failed to install sigaltstack!");

	struct sigaction action;
	action.sa_sigaction = SignalHandler;
	sigemptyset(&action.sa_mask);
	action.sa_flags = SA_SIGINFO | SA_ONSTACK;

	sigaction(SIGILL, &action, 0);
	sigaction(SIGBUS, &action, 0);
	sigaction(SIGFPE, &action, 0);
	sigaction(SIGSEGV, &action, 0);
	sigaction(SIGPIPE, &action, 0);
	sigaction(SIGABRT, &action, 0);
	return true;
}
