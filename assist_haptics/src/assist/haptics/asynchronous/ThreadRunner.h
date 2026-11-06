#pragma once

#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/components/RTScheduler.h>

#include <atomic>

namespace assist::haptics {

/// @brief Controls Haptic node to either pause or resume their inner thread.
struct ThreadControlEvent {
    ThreadControlEvent(bool pause) : m_paused(pause) {}

    inline bool is_paused() { return m_paused; }
    inline bool is_resumed() { return !m_paused; }

private:
    bool m_paused;
};

/**
 * @brief A small interface providing basic thread-safe control helper function.
 */
class ThreadRunner : public virtual core::SimpleTaskNode
    , public core::TaskInput_OnSignal<ThreadControlEvent>
{
private:
    using clock_t = std::chrono::high_resolution_clock;
    clock_t::time_point m_last_tick;

    std::atomic<bool> m_is_running;
    std::atomic<bool> m_pause_required;
    std::atomic<bool> m_pause_granted;

    std::thread m_thread;

public:
    SignalOut<core::RTEvent> ev_step;

    ThreadRunner(bool start_paused = true)
        : core::TaskInput_OnSignal<ThreadControlEvent>("sync", "Stops the thread to synchronize with the simulation.")
        , m_is_running(true)
        , m_pause_required(start_paused)
        , m_pause_granted(false)
        , m_thread(&ThreadRunner::execute, this)
        , ev_step(_init("step", "Thread step"))
    {}

    ~ThreadRunner() {
        m_is_running = false;
        m_pause_required = false;
        m_pause_required.notify_all();
        m_thread.join();
    }

    void on_signal(ThreadControlEvent* ev) override {
        set_pause(ev->is_paused());
    }

private:
    void execute() {
        std::cout << "[ThreadRunner] Starting.\n";
        while(m_is_running) {
            wait_if_paused();
            if (!m_is_running) break;
            ev_step.notify_event(get_dt());
        }
        std::cout << "[ThreadRunner] Stopping.\n";
    }

    /// @brief Passively wait until a resume control is sent.
    /// Should be called at the start of the controlled thread
    void wait_if_paused() {
        while(m_is_running && m_pause_required.load()) {
            m_pause_granted = true;
            m_pause_granted.notify_all();
            m_pause_required.wait(true);
            m_pause_granted = false;
            m_pause_granted.notify_all();
        }
    }

    /// @brief Ask the thread to pause or resume. If paused, passively wait until the thread effectively pauses.
    /// Should be called from the control thread
    inline void set_pause(bool do_pause) {
        m_pause_required.store(do_pause);
        m_pause_required.notify_all();
        if(do_pause) {
            while(!m_pause_granted.load())
                m_pause_granted.wait(false);
        } else {
            // Do not report a resume until the worker has actually left its
            // paused state. Otherwise the next pause can observe a stale ack.
            while(m_pause_granted.load())
                m_pause_granted.wait(true);
            m_last_tick = clock_t::now();
        }
    }

    /// @brief Returns the elapsed time since the last call to get_dt
    double get_dt() {
        auto tick = m_last_tick;
        m_last_tick = clock_t::now();
        return std::chrono::duration_cast<std::chrono::microseconds>(m_last_tick - tick).count() / 1000000.0;
    }
};


/// @brief A node to control haptic interfaces.
class ThreadController : public core::SimpleTaskNode {
public:
    core::SignalOut<ThreadControlEvent> ev_control;

    ThreadController()
        : ev_control(_init("control", "Control haptic thread"))
    {
        s_controllers.push_back(this);
    }

    ~ThreadController() {
        for(ThreadController *& controller : s_controllers) {
            if(controller != this) continue;

            // O(1) deletion
            controller = s_controllers.back();
            s_controllers.pop_back();
        }
     }

    void start() const { ev_control.notify_event(false); }
    void stop() const { ev_control.notify_event(true); }

    /// @brief A list of instanciated controllers to easily iterate over them.
    /// It is used by the Controller menu GUI
    inline static std::vector<ThreadController*> s_controllers = {};
};


} // namespace assist::haptics
