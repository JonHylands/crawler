"""Notifications on the robot's owner's phone, through ntfy (https://ntfy.sh, or one's own server).

Off until the robot's computer has a file naming the topic's address, one line, in
~/.config/robot-notify-url (not in git: anyone who knows the address can read and send there):

    https://<ntfy server>/<topic>

The phone's ntfy app subscribes to the same topic. To try it:

    python3 -m autonomy.notify "Hello from the robot"

Sending is on its own thread, so a slow or missing network never holds up the control loop. It needs
the robot to reach the server: on the robot's own access point, nothing gets out. Standard library only.
"""

import os
import sys
import threading
import time
import urllib.request

from .log import log

URL_FILE = '~/.config/robot-notify-url'


def post(url, title, message, priority):
    request = urllib.request.Request(url, data=message.encode('utf-8'), method='POST',
                                     headers={'Title': title, 'Priority': str(priority)})
    with urllib.request.urlopen(request, timeout=5):
        pass


class Notifier:

    TRIES = 3
    RETRY_S = 5.0

    def __init__(self, url=None, post=post, sleep=time.sleep):
        self.url = url                    # None: say nothing
        self.post = post
        self.sleep = sleep
        self.threads = []

    @classmethod
    def from_file(cls, path=URL_FILE):
        try:
            with open(os.path.expanduser(path)) as f:
                url = f.read().strip()
        except OSError:
            url = ''
        if url and not url.startswith(('http://', 'https://')):
            log('{} isn\'t a web address: no phone notifications'.format(path), 'Notify')
            url = ''
        return cls(url or None)

    def send(self, title, message, urgent=False):
        """title: plain ASCII (it goes in an HTTP header)."""
        if self.url is None:
            return
        thread = threading.Thread(target=self._send, args=(title, message, 5 if urgent else 4),
                                  name='notify', daemon=True)
        self.threads = [t for t in self.threads if t.is_alive()] + [thread]
        thread.start()

    def _send(self, title, message, priority):
        for attempt in range(self.TRIES):
            if attempt:
                self.sleep(self.RETRY_S)
            try:
                self.post(self.url, title, message, priority)
                return True
            except Exception as ex:       # (never the address: it's as good as a password)
                problem = type(ex).__name__
        log('The phone wasn\'t told "{}": {}'.format(message, problem), 'Notify')
        return False

    def wait(self, seconds):
        """Give what's being sent up to this long to go: before a shutdown, say."""
        end = time.monotonic() + seconds
        for thread in self.threads:
            thread.join(max(0.0, end - time.monotonic()))


def main(argv=None):
    words = sys.argv[1:] if argv is None else argv
    notifier = Notifier.from_file()
    if notifier.url is None:
        sys.exit('No address in {}'.format(URL_FILE))
    if not notifier._send('Robot', ' '.join(words) or 'A test', 3):
        sys.exit('It didn\'t go')
    print('Sent')


if __name__ == '__main__':
    main()
