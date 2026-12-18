// Standalone AppKit latch. A click in another foreground app must work on first press.
#import "monitor.h"
#import <Cocoa/Cocoa.h>
#import <fcntl.h>
#import <signal.h>
#import <sys/file.h>
#import <unistd.h>

static BOOL latched = NO;
static void stop(void) {
    latched = YES;
    int manual = open("MANUAL", O_CREAT | O_WRONLY | O_CLOEXEC, 0600);
    if (manual >= 0)
        close(manual);
    unlink("PARK");
    unlink("RESUME");
    unlink("CAN_PARK");
    unlink("CAN_RESUME");
    int fd = open("STOP", O_CREAT | O_WRONLY | O_CLOEXEC, 0600);
    if (fd >= 0)
        close(fd);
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

@interface ParkButton : NSButton
@property double confirmUntil;
@property BOOL resume;
@end
@implementation ParkButton
- (BOOL)acceptsFirstMouse:(NSEvent *)event {
    return YES;
}
- (void)mouseDown:(NSEvent *)event {
    if (!self.enabled || !latched || access(self.resume ? "CAN_RESUME" : "CAN_PARK", F_OK) != 0)
        return;
    double now = NSProcessInfo.processInfo.systemUptime;
    if (self.confirmUntil > now && self.confirmUntil - now < 3.6) {
        self.confirmUntil = 0;
        if (rename("STOP", self.resume ? "RESUME" : "PARK") == 0)
            latched = NO;
    } else {
        self.confirmUntil = now + 4;
    }
}
@end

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
            initWithContentRect:NSMakeRect(NSMaxX(r) - 432, NSMaxY(r) - 448, 408, 428)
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
        StopButton *b = [[StopButton alloc] initWithFrame:NSMakeRect(12, 342, 384, 74)];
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
        NSView *actions = surface(body, NSMakeRect(22, 122, 364, 46), 10);
        actions.hidden = YES;
        ParkButton *park = [[ParkButton alloc] initWithFrame:NSMakeRect(6, 3, 176, 40)];
        park.bezelStyle = NSBezelStyleRounded;
        park.title = @"Open & Park";
        park.enabled = NO;
        [actions addSubview:park];
        ParkButton *resume = [[ParkButton alloc] initWithFrame:NSMakeRect(182, 3, 176, 40)];
        resume.bezelStyle = NSBezelStyleRounded;
        resume.resume = YES;
        resume.title = @"Resume";
        resume.enabled = NO;
        [actions addSubview:resume];
        if (argc > 2 && !strcmp(argv[2], "--test")) {
            [b mouseDown:NSEvent.new];
            if (access("STOP", F_OK) != 0)
                return 3;
            park.enabled = YES;
            [park mouseDown:NSEvent.new];
            if (access("STOP", F_OK) != 0)
                return 4;
            [@"" writeToFile:@"CAN_PARK" atomically:YES encoding:NSUTF8StringEncoding error:nil];
            [park mouseDown:NSEvent.new];
            if (access("STOP", F_OK) != 0)
                return 5;
            park.confirmUntil = NSProcessInfo.processInfo.systemUptime + 3;
            [park mouseDown:NSEvent.new];
            if (access("PARK", F_OK) != 0 || access("STOP", F_OK) == 0)
                return 6;
            [b mouseDown:NSEvent.new];
            if (access("STOP", F_OK) != 0 || access("PARK", F_OK) == 0)
                return 7;
            [@"" writeToFile:@"CAN_RESUME" atomically:YES encoding:NSUTF8StringEncoding error:nil];
            resume.enabled = YES;
            [resume mouseDown:NSEvent.new];
            if (access("STOP", F_OK) != 0)
                return 8;
            resume.confirmUntil = NSProcessInfo.processInfo.systemUptime + 3;
            [resume mouseDown:NSEvent.new];
            if (access("RESUME", F_OK) != 0 || access("STOP", F_OK) == 0)
                return 9;
            [b mouseDown:NSEvent.new];
            return access("STOP", F_OK) != 0 || access("RESUME", F_OK) == 0;
        }
        [window makeKeyAndOrderFront:nil];
        startPreview(video);
        watchPhotos(tiles);
        [window orderFrontRegardless];
        [NSTimer
            scheduledTimerWithTimeInterval:.04
                                   repeats:YES
                                     block:^(NSTimer *timer) {
                                       if (access("STOP", F_OK) == 0)
                                           latched = YES;
                                       if (latched && access("STOP", F_OK) != 0) {
                                           if (access("PARK", F_OK) == 0 || access("RESUME", F_OK) == 0)
                                               latched = NO;
                                           else
                                               stop();
                                       }

                                       BOOL canPark = latched && access("CAN_PARK", F_OK) == 0;
                                       BOOL canResume = latched && access("CAN_RESUME", F_OK) == 0;
                                       resume.enabled = canResume;
                                       if (!canResume)
                                           resume.confirmUntil = 0;
                                       resume.title =
                                           resume.confirmUntil > NSProcessInfo.processInfo.systemUptime
                                               ? @"Confirm Resume"
                                               : @"Resume";
                                       park.enabled = canPark;
                                       if (!canPark)
                                           park.confirmUntil = 0;
                                       BOOL confirm =
                                           park.confirmUntil > NSProcessInfo.processInfo.systemUptime;
                                       park.title = confirm ? @"Confirm Open & Park" : @"Open & Park";
                                       actions.hidden = !(canResume || canPark);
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
