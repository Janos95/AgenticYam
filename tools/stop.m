// Standalone AppKit latch. A click in another foreground app must work on first press.
#import "monitor.h"
#import <Cocoa/Cocoa.h>
#import <fcntl.h>
#import <signal.h>
#import <sys/file.h>
#import <unistd.h>

static BOOL latched = NO, homeWanted = NO;
static BOOL has(const char *name) {
    return access(name, F_OK) == 0;
}
static void stop(void) {
    latched = YES;
    homeWanted = NO;
    unlink("HOME");
    unlink("RESUME");
    unlink("CAN_HOME");
    unlink("CAN_RESUME");
    int fd = open("STOP", O_CREAT | O_WRONLY | O_CLOEXEC, 0600);
    if (fd >= 0)
        close(fd);
}
// A live controller process owns the arm. After a crash its file names a dead process.
static BOOL running(void) {
    int pid = [NSString stringWithContentsOfFile:@"session" encoding:NSUTF8StringEncoding error:NULL]
                  .intValue;
    return pid > 0 && kill(pid, 0) == 0;
}
static BOOL canResume(void) {
    return latched && (has("CAN_RESUME") || !running());
}
static void resume(void) {
    if (!canResume())
        return;
    homeWanted = NO;
    // The controller only continues on RESUME. With none running this just clears the stop.
    if (running() ? rename("STOP", "RESUME") == 0 : unlink("STOP") == 0)
        latched = NO;
}
// Home is a stop first. The arm returns once the controller has checked the hold.
static void home(void) {
    if (!running())
        return;
    if (!latched)
        stop();
    homeWanted = YES;
}
static void poll(void) {
    if (has("STOP"))
        latched = YES;
    else if (latched) {
        if (has("HOME") || has("RESUME"))
            latched = NO;
        else
            stop();
    }
    if (!latched || !running())
        homeWanted = NO;
    if (!homeWanted)
        return;
    BOOL checked = has("CAN_RESUME"); // Published after CAN_HOME.
    if (has("CAN_HOME")) {
        homeWanted = NO;
        if (rename("STOP", "HOME") == 0)
            latched = NO;
    } else if (checked) {
        homeWanted = NO; // Not available at this point of the session. Stay stopped.
    }
}
@interface StopButton : NSButton
@end
@implementation StopButton
- (BOOL)acceptsFirstMouse:(NSEvent *)event {
    return YES;
}
- (void)mouseDown:(NSEvent *)event {
    stop();
}
- (void)rightMouseDown:(NSEvent *)event {
    stop();
}
@end

@interface ActionButton : NSButton
@property(copy) void (^press)(void);
@end
@implementation ActionButton
- (BOOL)acceptsFirstMouse:(NSEvent *)event {
    return YES;
}
- (void)mouseDown:(NSEvent *)event {
    if (self.enabled)
        self.press();
}
@end

static ActionButton *action(NSView *parent, NSRect rect, void (^press)(void)) {
    ActionButton *b = [[ActionButton alloc] initWithFrame:rect];
    b.bordered = NO;
    b.wantsLayer = YES;
    b.layer.cornerRadius = 10;
    b.press = press;
    [parent addSubview:b];
    return b;
}
static void show(ActionButton *b, NSString *title, BOOL enabled) {
    b.enabled = enabled;
    b.layer.backgroundColor = [NSColor colorWithWhite:enabled ? .30 : .14 alpha:1].CGColor;
    b.attributedTitle = [[NSAttributedString alloc]
        initWithString:title
            attributes:@{
                NSFontAttributeName : [NSFont systemFontOfSize:16 weight:NSFontWeightSemibold],
                NSForegroundColorAttributeName : [NSColor colorWithWhite:enabled ? 1 : .45 alpha:1]
            }];
}

static void put(const char *name) {
    close(open(name, O_CREAT | O_WRONLY, 0600));
}
// Runs in an empty folder, without a window.
static int selfTest(StopButton *b) {
    NSEvent *click = NSEvent.new;
    [b mouseDown:click];
    home();
    if (!has("STOP") || homeWanted)
        return 3; // No session: STOP latches and Home does nothing.
    resume();
    if (has("STOP") || has("RESUME") || latched)
        return 4; // No session: Resume clears the stop.
    [@(getpid()).stringValue writeToFile:@"session" atomically:YES encoding:NSUTF8StringEncoding error:nil];
    [b mouseDown:click];
    resume();
    poll();
    if (!has("STOP"))
        return 5; // Not rechecked yet.
    put("CAN_RESUME");
    resume();
    if (!has("RESUME") || has("STOP"))
        return 6;
    poll();
    home();
    poll();
    if (!has("STOP") || has("HOME") || has("RESUME") || !homeWanted)
        return 7; // Home stops first, then waits for the recheck.
    put("CAN_HOME");
    put("CAN_RESUME");
    poll();
    if (!has("HOME") || has("STOP"))
        return 8;
    [b mouseDown:click];
    if (!has("STOP") || has("HOME"))
        return 9;
    home();
    [b mouseDown:click];
    put("CAN_HOME");
    poll();
    if (!has("STOP") || has("HOME"))
        return 10; // STOP cancels a waiting Home.
    unlink("CAN_HOME");
    home();
    put("CAN_RESUME");
    poll();
    if (!has("STOP") || has("HOME") || homeWanted)
        return 11; // Home unavailable: stay stopped.
    unlink("STOP");
    poll();
    return has("STOP") ? 0 : 12; // A removed flag is not a release.
}

int main(int argc, char **argv) {
    @autoreleasepool {
        if (argc < 2 || chdir(argv[1]))
            return 1;
        int lock = open("panel.lock", O_CREAT | O_RDWR, 0600);
        if (lock < 0 || flock(lock, LOCK_EX | LOCK_NB))
            return 2;
        NSApplication *app = NSApplication.sharedApplication;
        [app setActivationPolicy:NSApplicationActivationPolicyAccessory];
        NSRect r = NSScreen.mainScreen.visibleFrame;
        NSPanel *window = [[NSPanel alloc]
            initWithContentRect:NSMakeRect(NSMaxX(r) - 432, NSMaxY(r) - 500, 408, 480)
                      styleMask:NSWindowStyleMaskBorderless | NSWindowStyleMaskNonactivatingPanel
                        backing:NSBackingStoreBuffered
                          defer:NO];
        window.title = @"YAM   •   Software stop";
        window.level = NSFloatingWindowLevel;
        window.hidesOnDeactivate = NO;
        window.movableByWindowBackground = YES;
        window.collectionBehavior =
            NSWindowCollectionBehaviorCanJoinAllSpaces | NSWindowCollectionBehaviorFullScreenAuxiliary;
        window.backgroundColor = NSColor.clearColor;
        window.opaque = NO;
        window.hasShadow = YES;
        window.appearance = [NSAppearance appearanceNamed:NSAppearanceNameDarkAqua];
        NSView *body = surface(window.contentView, window.contentView.bounds, 18);
        body.layer.backgroundColor = [NSColor colorWithWhite:.072 alpha:1].CGColor;
        NSView *video = surface(body, NSMakeRect(12, 114, 384, 216), 11);
        NSMutableArray *tiles = [NSMutableArray array];
        for (int i = 0; i < 3; i++) {
            Observation *tile =
                [[Observation alloc] initWithFrame:NSMakeRect(12 + 131 * i, 11, 122, 91)];
            [body addSubview:tile];
            [tiles addObject:tile];
        }
        StopButton *b = [[StopButton alloc] initWithFrame:NSMakeRect(12, 394, 384, 74)];
        b.bordered = NO;
        b.wantsLayer = YES;
        b.layer.cornerRadius = 12;
        b.layer.backgroundColor = [NSColor colorWithSRGBRed:.88 green:.025 blue:.065 alpha:1].CGColor;
        b.attributedTitle = [[NSAttributedString alloc]
            initWithString:@"STOP"
                attributes:@{
                    NSFontAttributeName : [NSFont systemFontOfSize:43 weight:NSFontWeightHeavy],
                    NSForegroundColorAttributeName : NSColor.whiteColor
                }];
        [body addSubview:b];
        ActionButton *again = action(body, NSMakeRect(12, 340, 187, 44), ^{
          resume();
        });
        ActionButton *back = action(body, NSMakeRect(209, 340, 187, 44), ^{
          home();
        });
        if (argc > 2 && !strcmp(argv[2], "--test"))
            return selfTest(b);
        NSView *phone = surface(body, NSZeroRect, 11);
        body.autoresizingMask = NSViewWidthSizable;
        // With a phone the panel widens to the left: wrist images left, phone images right.
        void (^layout)(BOOL) = ^(BOOL two) {
          CGFloat w = two ? 784 : 408, half = (w - 34) / 2;
          NSRect f = window.frame;
          f.origin.x += f.size.width - w;
          f.size.width = w;
          [window setFrame:f display:YES];
          b.frame = NSMakeRect(12, 394, w - 24, 74);
          again.frame = NSMakeRect(12, 340, half, 44);
          back.frame = NSMakeRect(22 + half, 340, half, 44);
          video.frame = two ? NSMakeRect(12, 116, 376, 212) : NSMakeRect(12, 114, 384, 216);
          phone.frame = NSMakeRect(396, 116, 376, 212);
          phone.hidden = !two;
          shown.frame = video.bounds;
          for (NSUInteger i = 0; i < tiles.count; i++) {
              Observation *t = tiles[i];
              t.frame = two ? NSMakeRect(12 + 256 * i, 10, 248, 98) : NSMakeRect(12 + 131 * i, 11, 122, 91);
              [t arrange];
          }
        };
        layout(NO);
        [window makeKeyAndOrderFront:nil];
        startPreview(video);
        watchPhotos(tiles);
        watchPhone(phone, layout);
        [window orderFrontRegardless];
        [NSTimer
            scheduledTimerWithTimeInterval:.04
                                   repeats:YES
                                     block:^(NSTimer *timer) {
                                       poll();
                                       BOOL live = running();
                                       show(again, live || !latched ? @"Resume" : @"Clear stop",
                                            canResume());
                                       show(back, homeWanted ? @"Checking…" : @"Back to home",
                                            live && !homeWanted &&
                                                !(has("CAN_RESUME") && !has("CAN_HOME")));
                                       static BOOL wasLatched = NO;
                                       if (latched != wasLatched) {
                                           wasLatched = latched;
                                           b.attributedTitle = [[NSAttributedString alloc]
                                               initWithString:latched ? @"STOPPED" : @"STOP"
                                                   attributes:@{
                                                       NSFontAttributeName :
                                                           [NSFont systemFontOfSize:43
                                                                             weight:NSFontWeightHeavy],
                                                       NSForegroundColorAttributeName :
                                                           NSColor.whiteColor
                                                   }];
                                           b.layer.backgroundColor =
                                               [NSColor colorWithSRGBRed:latched ? .55 : .88
                                                                   green:.025
                                                                    blue:.065
                                                                   alpha:1]
                                                   .CGColor;
                                       }
                                       if (window.isVisible) {
                                           NSString *pulse = [NSString
                                               stringWithFormat:@"%f",
                                                                NSProcessInfo.processInfo.systemUptime];
                                           [pulse writeToFile:@"heartbeat"
                                                   atomically:YES
                                                     encoding:NSUTF8StringEncoding
                                                        error:nil];
                                       }
                                     }];
        [app run];
        stop();
    }
    return 0;
}
