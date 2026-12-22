# Other people's parts

NC Patcher is covered by [LICENSE](LICENSE). These parts belong to other people and keep their own licences.

## mx5rw - the ECU security key
The seed -> key calculation of the Flash tab (Windows) and the Android app (used to unlock the ECU for reading and flashing) follows mx5rw:
https://github.com/petrolhead-electronics/mx5rw

    MIT License

    Copyright (c) 2026 Lavrentiy Ivanov <laffkin@gmail.com>

    Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated
    documentation files (the "Software"), to deal in the Software without restriction, including without limitation the
    rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to
    permit persons to whom the Software is furnished to do so, subject to the following conditions:

    The above copyright notice and this permission notice shall be included in all copies or substantial portions of
    the Software.

    THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE
    WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR
    COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR
    OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

## NC Flash - table definitions (Android app)
The Android app carries NC Flash's table definition file for LFJ1EE (`ncflash_meta/lfj1ee.xml`) as a separate data
file, unchanged apart from the patch tables, so the table editor works without NC Flash installed. That file is under
the GNU GPL-3.0, from https://github.com/cdufresne81/nc-flash, where its source and the full licence text are. NC Patcher
contains no NC Flash program code.

## usb-serial-for-android - USB cable adapters (Android app)
The Android app talks to USB cable adapters (vLinker FS and other ELM327 types) through usb-serial-for-android,
https://github.com/mik3y/usb-serial-for-android, Copyright (c) 2011-2013 Google Inc., 2013 Mike Wakerly, under the MIT
licence (the same permission and warranty text as mx5rw's above).

## Mazda
The ECU software the patches change belongs to Mazda. NC Patcher does not contain or distribute it.
