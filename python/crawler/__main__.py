"""Run Crawler.

    python3 -m crawler                                  # on the robot: missions from the URC
    python3 -m crawler --mission "Park course"          # on the robot, no URC: start it now (careful)
    python3 -m crawler --sim --mission "Park course"    # in the simulator, as fast as it goes
    python3 -m crawler --sim --mission "Park course" --svg run.svg --seed 3
    python3 -m crawler --sim --web                      # the web URC drives the sim, in real time:
                                                        # http://localhost:8080/ (a phone on the LAN too)
    python3 -m crawler --sim --live --mission "Park course"   # watch it in the run viewer, in real time:
                                                        # http://localhost:8765/
    python3 -m crawler --list                           # the missions

On the robot the run viewer is served live at http://<robot>:8765/ (--live-port 0: off), for a
phone, tablet or laptop on the robot's network.

Logs: logs/YYYY-MM-DD-crawler.log (text) and logs/runs/<start>_<mission>.jsonl (a record per
tick, for autonomy.replay and the run report).
"""

import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_WEB_DIR = os.path.normpath(os.path.join(HERE, '..', '..', '..', 'urc-large', 'web'))


def make_controller(platform, clock, log_dir, catalog, live=None):
    from autonomy.controller import Controller
    return Controller(platform, catalog, clock=clock, log_dir=log_dir, check_packets=True, live=live)


def start_live(args, default_host):
    """The live run viewer (autonomy/live.py), or None if it's off. Returns the hub."""
    if not args.live_port:
        return None
    import socket
    from autonomy.live import LiveHub, serve_live
    from autonomy.log import log
    hub = LiveHub()
    host = args.live_host or default_host
    try:
        server = serve_live(hub, host, args.live_port,
                            runs_dir=os.path.join(args.log_dir, 'runs') if args.log_dir else None)
    except OSError as ex:
        log('No live viewer on port {}: {}'.format(args.live_port, ex), 'Crawler')
        return None
    name = 'localhost' if host in ('127.0.0.1', 'localhost') else socket.gethostname() + '.local'
    log('Live run viewer: http://{}:{}/'.format(name, server.server_address[1]), 'Crawler')
    return hub


def find_mission(catalog, name):
    for c in catalog.categories:
        for m in c['missions']:
            if m['name'].lower() == name.lower():
                return c['name'], m
    return None, None


def run_sim(args, catalog):
    from crawler import sim
    from crawler.report import summary, write_svg
    cat, entry = find_mission(catalog, args.mission) if args.mission else (None, None)
    if args.mission and entry is None:
        sys.exit('No mission {!r} (python3 -m crawler --list)'.format(args.mission))
    world = args.world or (entry['definition'].get('sim_world') if entry else None) or 'park'
    web = None
    if args.web:
        from autonomy.urc_web import URCWebServer
        web = URCWebServer('CRAWLER', lambda p: None, web_dir=args.web_dir, port=args.web_port,
                           video_dir=os.path.join(args.log_dir, 'videos'))
        web.start()
        print('Web URC: http://localhost:{}/'.format(args.web_port))
    options = {'cat': cat or 'Courses'}
    if args.pause_at is not None:
        options['pause_at'] = args.pause_at
        options['resume_at'] = args.pause_at + 10
    live = start_live(args, '127.0.0.1') if args.live else None
    if live is not None:
        print('Live run viewer: http://localhost:{}/'.format(args.live_port))
    sim_run, controller = sim.run_sim(lambda platform, clock: make_controller(platform, clock, args.log_dir, catalog, live),
                                      world=world, mission=entry['name'] if entry else '', seed=args.seed,
                                      seconds=args.seconds, realtime=args.realtime or args.web or args.live, web=web,
                                      urc_options=options, echo_firmware=args.echo, camera_fov=args.camera_fov)
    print(json.dumps(summary(sim_run, controller), indent=2))
    if args.svg:
        write_svg(args.svg, sim_run, controller)
        print('Wrote', args.svg)
    controller.end_mission('sim ended')         # closes the cycle log with its end record
    if live is not None:
        import time
        time.sleep(2.0)                          # let the live viewers get the end record before the server goes


def run_robot(args, catalog):
    from autonomy.controller import Controller
    from autonomy.log import log
    from crawler.bioloid import BioloidMaster
    from crawler.config import CONFIG
    from crawler.platform import CrawlerPlatform
    from crawler.stm32 import STM32Board
    from crawler import control_table as ct
    port = args.port or CONFIG.bus_port
    try:
        board = STM32Board(BioloidMaster.open(port))
    except Exception as ex:
        sys.exit('Can\'t open the STM32\'s port {}: {}'.format(port, ex))
    if not board.ping():
        sys.exit('No answer from the STM32 (device {}) on {}'.format(ct.DEVICE_ID, port))
    log('STM32: {}'.format(board.identify()), 'Crawler')
    gps = None
    try:
        from crawler.gps import GPSReader
        gps = GPSReader(args.gps_port or CONFIG.gps_port, CONFIG.gps_baud, CONFIG.gps_hz).start()
    except Exception as ex:
        log('No GPS: {}'.format(ex), 'Crawler')
    perception = None
    if not args.no_camera:
        try:
            from crawler.oak import OAKPerception
            perception = OAKPerception(camera_height=CONFIG.camera_height, tilt=CONFIG.camera_tilt,
                                       step=CONFIG.obstacle_step, max_slope=CONFIG.obstacle_slope,
                                       y_down=CONFIG.camera_y_down, view=CONFIG.camera_view,
                                       cone_height=CONFIG.cone_height, cones=not args.no_cones,
                                       record=CONFIG.camera_record, stereo_yaw=CONFIG.camera_stereo_yaw,
                                       usb2=CONFIG.camera_usb2)
        except Exception as ex:
            log('No OAK-D: {}'.format(ex), 'Crawler')
    from autonomy.recording import recover
    videos = os.path.join(args.log_dir, 'videos')
    for path in recover(videos):
        log('Finished a recording that was cut short: {}'.format(os.path.basename(path)), 'Crawler')
    web = None
    if args.web_port:
        from autonomy.urc_web import URCWebServer
        web = URCWebServer('CRAWLER', lambda p: None, web_dir=args.web_dir, port=args.web_port, video_dir=videos)
        web.start()
    platform = CrawlerPlatform(board, gps, perception, web=web)
    from autonomy.notify import Notifier
    notifier = Notifier.from_file()
    controller = Controller(platform, catalog, log_dir=args.log_dir, check_packets=False,
                            live=start_live(args, '0.0.0.0'), notifier=notifier)
    if web is not None:
        from autonomy.phoneclock import SET_COMMAND, PhoneClock
        web.on_clock = PhoneClock(SET_COMMAND, busy=lambda: controller.brain is not None).offer
    if args.mission:
        cat, entry = find_mission(catalog, args.mission)
        if entry is None:
            sys.exit('No mission {!r}'.format(args.mission))
        controller.start_mission(entry['name'], cat)
        controller.paused = False
        board.urc_event(ct.URC_STATE_GO)     # no URC to say go: the Pi says it (RC still overrides nothing)
    try:
        controller.run()
    except KeyboardInterrupt:
        pass
    finally:
        platform.close()
        if controller.shutdown_requested:
            notifier.wait(8.0)
            os.system('sudo shutdown -h now')


def main(argv=None):
    sys.path.insert(0, os.path.dirname(HERE))
    parser = argparse.ArgumentParser(prog='python3 -m crawler')
    parser.add_argument('--sim', action='store_true', help='run in the simulator')
    parser.add_argument('--mission', help='start this mission at once')
    parser.add_argument('--list', action='store_true', help='list the missions')
    parser.add_argument('--world', help='sim world (default: the mission\'s sim_world)')
    parser.add_argument('--seed', type=int, default=1)
    parser.add_argument('--seconds', type=float, default=900.0, help='sim: stop after this much sim time')
    parser.add_argument('--realtime', action='store_true', help='sim: run at real speed')
    parser.add_argument('--pause-at', type=float, help='sim: the URC pauses at this time, for 10 s')
    parser.add_argument('--svg', help='sim: draw the run')
    parser.add_argument('--camera-fov', type=float, default=40.0,
                        help='sim: the cone detector\'s view, degrees (the OAK-D\'s crop: ~40; full: ~69)')
    parser.add_argument('--echo', action='store_true', help='sim: print the firmware\'s output')
    parser.add_argument('--web', action='store_true', help='sim: serve the web URC and drive the sim from it')
    parser.add_argument('--web-port', type=int, default=8080, help='web URC port (0: none)')
    parser.add_argument('--web-dir', default=DEFAULT_WEB_DIR)
    parser.add_argument('--port', help='the STM32\'s serial port')
    parser.add_argument('--gps-port')
    parser.add_argument('--no-camera', action='store_true')
    parser.add_argument('--no-cones', action='store_true', help='the OAK-D for depth only, no cone detector')
    parser.add_argument('--log-dir', default='logs')
    parser.add_argument('--experiment', help='new runs belong to this experiment (kept for later runs; '
                                             '"none" clears it): see autonomy/runinfo.py')
    parser.add_argument('--purpose', default='', help='with --experiment: what it\'s trying to find out')
    parser.add_argument('--live', action='store_true', help='sim: serve the live run viewer, and run in real time')
    parser.add_argument('--live-port', type=int, default=8765, help='the live run viewer\'s port (0: none)')
    parser.add_argument('--live-host', help='the address it listens on (default: all on the robot, '
                                            'localhost in the sim; 0.0.0.0 there for a tablet on the LAN)')
    args = parser.parse_args(argv)
    from crawler.catalog import make_catalog
    from autonomy.log import configure
    configure(log_dir=args.log_dir, robot='crawler', echo=not args.sim or args.web)
    if args.experiment:
        from autonomy import runinfo
        if args.experiment.lower() == 'none':
            runinfo.clear_experiment(args.log_dir)
        else:
            try:
                exp = runinfo.set_experiment(args.log_dir, args.experiment, args.purpose)
            except ValueError as ex:
                sys.exit(str(ex))
            print('New runs belong to experiment {}'.format(exp['id']))
    catalog = make_catalog(sim=args.sim)
    if args.list:
        for c in catalog.categories:
            print(c['name'])
            for m in c['missions']:
                print('   {:<20} {}'.format(m['name'], m['desc']))
        return
    if args.sim:
        run_sim(args, catalog)
    else:
        run_robot(args, catalog)


if __name__ == '__main__':
    main()
