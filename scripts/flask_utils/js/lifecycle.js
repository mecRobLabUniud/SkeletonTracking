/*
░█░░░▀█▀░█▀▀░█▀▀░█▀▀░█░█░█▀▀░█░░░█▀▀
░█░░░░█░░█▀▀░█▀▀░█░░░░█░░█░░░█░░░█▀▀
░▀▀▀░▀▀▀░▀░░░▀▀▀░▀▀▀░░▀░░▀▀▀░▀▀▀░▀▀▀

lifecycle.js - Closes the browser page when the web server stops or the
connection is lost.
*/

// ─────────────────────────────────────────────────────────────────────────────
// Close the browser page when the web server stops.
//
// The server emits "server_shutdown" on SIGINT/SIGTERM.  If the process dies
// without warning, the Socket.IO disconnect event is used instead: the page
// waits a short grace period for a reconnect, then closes.
//
// Browsers only allow window.close() for windows opened by a script.  When the
// page was opened by the OS/browser (the normal case here), close is blocked,
// so we also replace the stale UI with a clear "session ended" screen.
// ─────────────────────────────────────────────────────────────────────────────
const socket = io({
    reconnectionDelay: 500,
    reconnectionDelayMax: 2000,
});

const DISCONNECT_GRACE_MS = 3000;
let closeTimer = null;
let closing = false;

// ─────────────────────────────────────────────────────────────────────────────
// Close the page and show the session ended screen
// ─────────────────────────────────────────────────────────────────────────────
function sessionEnded(reason) {
    if (closing) return;
    closing = true;

    console.info(`[lifecycle] closing page: ${reason}`);

    // Stop the reconnect loop; the server is gone.
    try {
        socket.disconnect();
    } catch (err) {
        // Ignore: the connection may already be closed.
    }

    // Browsers only allow this for tabs opened by a script.  If close() is
    // blocked it is a no-op, and the fallback below cleans up the page.
    try {
        window.close();
    } catch (err) {
        // Ignore: some browsers throw when close is not allowed.
    }

    // If the browser refused to close the tab, at least remove the stale UI.
    window.setTimeout(() => {
        document.body.innerHTML = `
            <div style="
                height: 100vh;
                display: flex;
                flex-direction: column;
                align-items: center;
                justify-content: center;
                gap: 0.75rem;
                background: #3a3a3a;
                color: #dddddd;
                font-family: system-ui, sans-serif;
                text-align: center;
                padding: 2rem;
            ">
                <h1 style="margin: 0; font-size: 1.5rem;">Session ended</h1>
                <p style="margin: 0; opacity: 0.8;">
                    The tracking application is no longer running.<br>
                    You can close this tab.
                </p>
            </div>`;
        document.body.style.opacity = '1';
    }, 500);
}

// Explicit shutdown notification from web_interface.py.
socket.on('server_shutdown', (data) => {
    sessionEnded((data && data.reason) || 'server stopped');
});

// Abrupt stop / crash: no shutdown event is sent, so watch the connection.
socket.on('disconnect', (reason) => {
    if (reason === 'io client disconnect') return;
    if (closeTimer !== null) return;
    closeTimer = window.setTimeout(() => {
        closeTimer = null;
        if (!socket.connected) {
            sessionEnded('server disconnected');
        }
    }, DISCONNECT_GRACE_MS);
});

// A successful reconnect means the server is still alive; cancel the close.
socket.on('connect', () => {
    if (closeTimer !== null) {
        window.clearTimeout(closeTimer);
        closeTimer = null;
    }
});
