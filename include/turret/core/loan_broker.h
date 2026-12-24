#pragma once
// Lends hardware to other programs over a unix socket (`turretctl borrow`).
//
// A loan lasts exactly as long as the borrower's connection: when it closes,
// for any reason including kill -9, the device is reclaimed. The broker also
// makes sure only one service instance runs per socket path.
//
// Who may borrow: whoever can open the socket. It is created with mode 0660,
// so that is root, the service's user, and the optional group. The kernel
// checks supplementary groups there, which SO_PEERCRED alone would miss.
//
// Protocol, one request line per connection:
//   list                 -> "ok motors cameras"
//   status               -> "ok", then "<name> <state> <borrower>" per device
//                           (state: free / releasing / on_loan / returning)
//   borrow <a,b> <what>  -> "ok" once all are released, or "error <why>" with
//                           none taken. Keep the connection open; the broker
//                           sends "revoke" when it stops and needs them back.

#include <memory>
#include <string>
#include <vector>

#include "turret/core/loanable.h"

namespace turret {

class LoanBroker {
public:
    struct Options {
        std::string socket_path;
        std::string group;            // may also borrow; empty = owner and root only
        int revoke_wait_ms = 3000;    // on Stop: time for a borrower to let go
        int reclaim_delay_ms = 100;   // lets a killed borrower's program die first
    };

    // The devices must outlive the broker.
    LoanBroker(Options options, std::vector<Loanable*> devices);
    ~LoanBroker();  // Stop()

    // False with *error if another instance is running or the socket can't be made.
    bool Start(std::string* error);
    // Ends all loans and reclaims their devices. Waits for a running Release.
    void Stop();

    LoanBroker(const LoanBroker&) = delete;
    LoanBroker& operator=(const LoanBroker&) = delete;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace turret
