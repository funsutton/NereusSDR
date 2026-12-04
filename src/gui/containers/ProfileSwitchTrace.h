// SPDX-License-Identifier: GPL-3.0-or-later
//
// ProfileSwitchTrace: measures where a workspace profile switch spends its
// time, from the click through the meters' first GPU frames.
//
// Logged under nereus.container.timing, so turn it on with
//   QT_LOGGING_RULES="nereus.container.timing.debug=true"
//
// switchTo() times its own steps. The meters report their QRhi
// initialize(), releaseResources() and first render() after the switch,
// and a 5 ms watchdog timer records the longest time the GUI thread did
// not return to the event loop. A summary is logged 4 s after the switch.

#pragma once

#include "core/LogCategories.h"

#include <QElapsedTimer>
#include <algorithm>
#include <QObject>
#include <QString>
#include <QTimer>

namespace NereusSDR::ProfileSwitchTrace {

struct State {
    QElapsedTimer clock;
    QString name;
    bool active = false;
    int generation = 0;
    int meterInits = 0;
    double meterInitMs = 0.0;
    double meterInitMaxMs = 0.0;
    int meterReleases = 0;
    int meterFirstRenders = 0;
    double lastMeterInitAt = 0.0;
    double lastFirstRenderAt = 0.0;
    double lastTick = 0.0;
    double maxStall = 0.0;
    double maxStallAt = 0.0;
    double secondStall = 0.0;
    QTimer* watchdog = nullptr;
};

inline State& state()
{
    static State s;
    return s;
}

inline bool active() { return state().active; }

inline double elapsedMs()
{
    return state().active ? state().clock.nsecsElapsed() / 1.0e6 : -1.0;
}

inline int generation() { return state().generation; }

inline QString fmt(double ms) { return QString::number(ms, 'f', 1); }

inline void step(const QString& what, double ms)
{
    if (!state().active) {
        return;
    }
    qCDebug(lcContainerTiming).noquote()
        << QStringLiteral("profile switch [%1]: %2 took %3 ms (at %4 ms)")
               .arg(state().name, what, fmt(ms), fmt(elapsedMs()));
}

inline void meterInitialized(double ms)
{
    State& s = state();
    if (!s.active) {
        return;
    }
    ++s.meterInits;
    s.meterInitMs += ms;
    s.meterInitMaxMs = std::max(s.meterInitMaxMs, ms);
    s.lastMeterInitAt = elapsedMs();
}

inline void meterReleased()
{
    if (state().active) {
        ++state().meterReleases;
    }
}

inline void meterFirstRender()
{
    State& s = state();
    if (!s.active) {
        return;
    }
    ++s.meterFirstRenders;
    s.lastFirstRenderAt = elapsedMs();
}

inline void finish()
{
    State& s = state();
    if (!s.active) {
        return;
    }
    if (s.watchdog) {
        s.watchdog->stop();
        s.watchdog->deleteLater();
        s.watchdog = nullptr;
    }
    qCDebug(lcContainerTiming).noquote()
        << QStringLiteral("profile switch [%1] summary: meter GPU init %2 x, %3 ms total, "
                          "slowest %4 ms, last at %5 ms; meter GPU releases %6; first meter "
                          "frames %7, last at %8 ms; longest GUI stall %9 ms ending at %10 ms, "
                          "next longest %11 ms")
               .arg(s.name)
               .arg(s.meterInits)
               .arg(fmt(s.meterInitMs), fmt(s.meterInitMaxMs), fmt(s.lastMeterInitAt))
               .arg(s.meterReleases)
               .arg(s.meterFirstRenders)
               .arg(fmt(s.lastFirstRenderAt), fmt(s.maxStall), fmt(s.maxStallAt), fmt(s.secondStall));
    s.active = false;
}

inline void begin(const QString& name)
{
    finish();
    // Off unless nereus.container.timing debug output is on: no timers,
    // no bookkeeping, on an operator's switch.
    if (!lcContainerTiming().isDebugEnabled()) {
        return;
    }
    State& s = state();
    s = State{};
    s.name = name;
    s.active = true;
    ++s.generation;
    s.clock.start();
    // The watchdog only runs when the GUI thread is back in the event loop,
    // so the gap between two ticks is how long the thread was busy.
    s.watchdog = new QTimer;
    s.watchdog->setTimerType(Qt::PreciseTimer);
    s.watchdog->setInterval(5);
    QObject::connect(s.watchdog, &QTimer::timeout, [] {
        State& st = state();
        const double now = elapsedMs();
        const double gap = now - st.lastTick;
        if (gap > st.maxStall) {
            st.secondStall = st.maxStall;
            st.maxStall = gap;
            st.maxStallAt = now;
        } else if (gap > st.secondStall) {
            st.secondStall = gap;
        }
        st.lastTick = now;
    });
    s.watchdog->start();
    const int gen = s.generation;
    QTimer::singleShot(4000, [gen] {
        if (state().active && state().generation == gen) {
            finish();
        }
    });
}

} // namespace NereusSDR::ProfileSwitchTrace
