import argparse
import signal
import threading
import webbrowser
from pathlib import Path

from control_app.controller import Controller
from control_app.native import NativeRobot
from control_app.server import ControlServer
from control_app.storage import Storage


def main():
    parser = argparse.ArgumentParser(prog='Kinova Control')
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--data', type=Path)
    parser.add_argument('--library', type=Path)
    parser.add_argument('--serial')
    parser.add_argument('--joint-limits', type=float, nargs='+')
    parser.add_argument('--no-browser', action='store_true')
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error('Port must be between 1 and 65535.')
    if args.data is None:
        args.data = Path(__file__).resolve().parent / 'data'
    robot_factory = lambda: NativeRobot(args.library, args.serial, args.joint_limits)
    controller = Controller(robot_factory, Storage(args.data))
    server = None
    timer = None
    def stop(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        server = ControlServer(('127.0.0.1', args.port), controller)
        url = 'http://127.0.0.1:%d' % args.port
        print('Kinova Control: ' + url, flush=True)
        print('Data: ' + str(args.data.resolve()), flush=True)
        if not args.no_browser:
            timer = threading.Timer(0.3, webbrowser.open, args=(url,))
            timer.daemon = True
            timer.start()
        server.serve_forever(poll_interval=0.1)
    except KeyboardInterrupt:
        pass
    except OSError as error:
        print('Cannot start the server: ' + str(error), flush=True)
        raise SystemExit(1) from error
    finally:
        if timer:
            timer.cancel()
        if server:
            server.server_close()
        controller.close()


if __name__ == '__main__':
    main()
