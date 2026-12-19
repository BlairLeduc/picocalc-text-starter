# picocalc-text-starter

This starter kit was created to get you started on the [PicoCalc](https://www.clockworkpi.com/picocalc) using the [Pico-Series C/C++ SDK](https://www.raspberrypi.com/documentation/microcontrollers/c_sdk.html). You can recreate the [text-based user interface](https://en.wikipedia.org/wiki/Text-based_user_interface) experience of the 1980's that are well suited for a mouseless system.

This starter does not consist of *best-of-bread* drivers for each component. It does provide enough capability to get **your project "started" fast**.


> [!CAUTION]
> You should already have, or will need to gain, knowledge of the Pico-series C/C++ SDK and writing embedded code for the Pico-series devices. You will require a [PicoCalc](https://www.clockworkpi.com/product-page/picocalc) to use these drivers.

This starter includes drivers for:

- Audio (one voice per left/right channel)
- Display (multicolour text with ANSI escape code emulation)
- Keyboard
- Serial port
- SD Card (FAT12, FAT16, FAT32 and exFAT, using [FatFs](http://elm-chan.org/fsw/ff/))
- Southbridge functions (keyboard, battery, backlights, power)
- The [PicoCalc shell](https://github.com/BlairLeduc/picocalc-shell) on an RP2350: return to it, and date files with its clock

See below for more information on integration with the C standard library and the REPL provided to demonstrate the drivers.

> [!WARNING]
> This starter is not designed, nor intended, to create graphical or sprite-based games. Hopefully, other starters are available that can help you, though you could easily create text-based games.

> [!TIP]
> This is a starter project. Feel free to take bits and pieces and modify what is here to suit ***your*** project. The drivers are independent of each other; cherry-pick what you need for your project. 

# Getting Started

Hello, world!

``` C
#include <stdio.h>

// Include driver headers here
#include "drivers/picocalc.h"

int main()
{
    picocalc_init();

    // Your project starts here
    printf("Hello, world!\n");

    return 0;
}
```


## Configuration

If you are using [Visual Studio Code](https://code.visualstudio.com) and the [Raspberry Pi Pico](https://marketplace.visualstudio.com/items?itemName=raspberry-pi.raspberry-pi-pico) extension, remember to "Switch Board" to the Pico you are using.

> [!TIP]
> Make sure you update `CMakeLists.txt` to set the board to the Pico you are using (PICO_BOARD) and update the WiFi board list at the end of the file if you are using a third-party board. 

**Always use the latest Pico SDK**. This starter is designed to work with the latest Pico SDK. If you are using an older version, you may need to update your SDK or modify the code to work with the older version. The file system, FatFs, comes with the Pico SDK, so there is nothing else to install.

## Building from the command line

On macOS or Linux, `./build.sh` builds the firmware into `build/picocalc-text-starter.uf2`. It uses the SDK and tools the VS Code extension installs in `~/.pico-sdk`, at the versions `CMakeLists.txt` names, so the result matches a build in VS Code. Set `PICO_SDK_PATH` to use your own SDK instead.

```
./build.sh              # build for the board CMakeLists.txt sets (or the last one built)
./build.sh -b pico2_w   # build for another board
./build.sh -c           # clean build
./build.sh -h           # all the options
```


## Troubleshooting

**Keys do nothing?** Check the PicoCalc's keyboard BIOS. The keyboard driver is known to work with the official version 1.4; a third-party BIOS may not report keys the way the driver expects ([#28](https://github.com/BlairLeduc/picocalc-text-starter/issues/28)). Going back to the official BIOS fixed it there. The **poweroff** and **reset** commands need version 1.4 too.


# Standard C Library

By default, this starter routes `stdout` and `stdin` to the display and keyboard. You can use the standard C library functions to print to the display and read from the keyboard. For example:

``` C
#include <stdio.h>
#include "drivers/picocalc.h"

int main()
{
    char buffer[100];

    picocalc_init();

    printf("Enter your name: ");
    scanf("%99s", buffer);
    printf("Hello, %s!\n", buffer);

    return 0;
}
```

If you want to use standard C library file I/O functions, include `drivers/clib.c` in your project. This will allow you to use `fopen`, `fread`, `fwrite`, `fseek`, `remove`, `rename`, `stat`, `mkdir` and the other file functions with the SD card, with up to 16 files open at once. To list a directory or change the current directory, call FatFs directly; see [File System](docs/filesystem.md).

``` C
#include <stdio.h>
#include "drivers/picocalc.h"

int main()
{
    picocalc_init();

    FILE *fp = fopen("/test.txt", "w+");
    if (fp)
    {
        fprintf(fp, "Hello, PicoCalc!\n");
        fclose(fp);
    }
    else
    {
        printf("Failed to open file.\n");
    }

    return 0;
}
```


# PicoCalc Shell

On an RP2350 (Pico 2, Pico 2 W, Pico Plus 2), a program can be started from the [PicoCalc shell](https://github.com/BlairLeduc/picocalc-shell) (v1.1 or later). This starter then:

- dates the files it writes with the time the shell keeps, in the shell's time zone (see [File System](docs/filesystem.md#fs_set_time_source))
- returns to the shell with the REPL's **exit** command, which calls `picocalc_shell_exit()`

Both come from the shell's header, `third_party/picocalc-shell/picocalc_shell.h`, which needs the program to link `hardware_powman` for the time (`CMakeLists.txt` does this on an RP2350). Close your files before returning to the shell: the reboot doesn't wait for them.

Started any other way, such as copied on in BOOTSEL, files are dated 1 January 1980 and **exit** says it cannot return. On an RP2040, the shell's header is left out of the build.


# Starter Demonstration REPL

The main entry point for this starter is a simple REPL to run demos and tests of the drivers and the functioning of your PicoCalc. 

> [!NOTE]
> The REPL is provided only for the demonstration of this library. You will discard and replace the REPL with your project.

## Commands

These commands provide examples of how to use the drivers:

- **backlight** - Displays or sets the backlight values for the display and keyboard
- **battery** – Displays the battery level and status (graphically)
- **beep** – Play a simple beep sound
- **box** – Draws a yellow box using special graphics characters
- **bye** – Reboots the device into BOOTSEL mode
- **cls** – Clears the display
- **cd** – Change the current directory
- **dir** – Display the contents of the current directory
- **exit** – Return to the [PicoCalc shell](https://github.com/BlairLeduc/picocalc-shell) (RP2350 only, when the shell started the program)
- **free** – Shows the free space remaining on the SD card
- **mkdir** – Create a new directory
- **mkfile** – Create a new file
- **mv** – Move a file or directory
- **more** – Display the contents of a file
- **play** – Play a named song (use 'songs' for a list of available songs)
- **poweroff** – Powers off the device after a delay (requires BIOS 1.4)
- **pwd** – Displays the current directory
- **reset** – Resets the device after a delay (requires BIOS 1.4)
- **rm** – Remove a file
- **rmdir** – Remove a directory
- **sdcard** – Provides information about the inserted SD card
- **songs** – List all available songs
- **test** – Run a named test (use 'tests' for a list of available tests)
- **tests** – List all available tests
- **width** – Set the width of the display
- **help** – Lists the available commands

## Songs

A fun song library is provided to give additional testing the audio driver and hardware.

- **baa** – Baa Baa Black Sheep
- **birthday** – Happy Birthday
- **canon** – Canon in D
- **elise** – Fur Elise
- **macdonald** – Old MacDonald Had a Farm
- **mary** – Mary Had a Little Lamb
- **moonlight** – Moonlight Sonata
- **ode** – Ode to Joy (Beethoven)
- **spider** – Itsy Bitsy Spider
- **twinkle** – Twinkle Twinkle Little Star

## Tests

Tests to make sure the hardware and drivers are working correctly.

- **audio** – Test the audio driver with different notes, distinct left/right separation, melodies bouncing between channels, and harmonious intervals. 
- **display** – Display driver stress test with scrolling lines of different colours, writing ANSI escape codes and characters as quickly as possible. Note: characters processed includes the processing of escape squences where characters displayed are the number of characters drawn on the display.
- **keyboard** – Test the keyboard driver by pressing keys and displaying the key codes. Press 'Brk' to exit the test.
- **lcd** – Basic test of the LCD driver.
- **fs** – Test the file system with different file operations (create, read, write, delete) and verify the integrity of the file system.


# High-Level Drivers

Documentation for the high-level drivers. These drivers use low-level drivers to function.

- [PicoCalc](docs/picocalc.md) – pseudo driver configures the southbridge, display and keyboard drivers
- [Display](docs/display.md) – emulates an ANSI terminal
- [Keyboard](docs/keyboard.md) – uses a timer loop that polls the PicoCalc's southbridge for key presses
- [File System](docs/filesystem.md) – read and write files on the SD card with ChaN's FatFs (replaces the FAT32 driver of v0.16 and earlier)


# Low-Level Drivers

Documentation for the low-level drivers. These drivers talk directly to the hardware.

- [Audio](docs/audio.md) – simple audio driver can play stereo notes
- [LCD](docs/lcd.md) – driver for the LCD display that is optimised for displaying text
- [SD Card](docs/sdcard.md) – driver that allows file systems to talk to the SD card
- [Serial](docs/serial.md) – driver for the USB C serial port
- [Southbridge](docs/southbridge.md) – interfaces to the low-speed devices (keyboard, backlight, battery)
