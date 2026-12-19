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
    unlink("CAN_GUIDE");
    unlink("CAN_DISABLE");
    unlink("GUIDE");
    unlink("DISABLE");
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

@interface RecoveryButton : NSButton
@property double confirmUntil;
@property(copy) NSString *commandName;
@property(copy) NSString *caption;
@end
@implementation RecoveryButton
- (BOOL)acceptsFirstMouse:(NSEvent *)event {
    return YES;
}
- (const char *)permission {
    return [@"CAN_" stringByAppendingString:self.commandName].fileSystemRepresentation;
}
- (void)mouseDown:(NSEvent *)event {
    if (!self.enabled || !latched || access(self.permission, F_OK) || access("STOP", F_OK))
        return;
    double now = NSProcessInfo.processInfo.systemUptime;
    if (self.confirmUntil > now && self.confirmUntil - now < 3.6) {
        self.confirmUntil = 0;
        if ([self.commandName isEqual:@"GUIDE"] || [self.commandName isEqual:@"DISABLE"]) {
            rename(self.permission, self.commandName.fileSystemRepresentation);
        } else if (rename("STOP", self.commandName.fileSystemRepresentation) == 0) {
            latched = NO;
        }
    } else {
        self.confirmUntil = now + 4;
    }
}
@end

static RecoveryButton *button(NSView *parent, NSString *action, NSString *caption) {
    RecoveryButton *b = [[RecoveryButton alloc] initWithFrame:NSZeroRect];
    b.bezelStyle = NSBezelStyleRounded;
    b.commandName = action;
    b.caption = caption;
    b.enabled = NO;
    b.font = [NSFont systemFontOfSize:12];
    [parent addSubview:b];
    return b;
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
        RecoveryButton *park = button(actions, @"PARK", @"Open & Park");
        RecoveryButton *resume = button(actions, @"RESUME", @"Resume");
        RecoveryButton *guide = button(actions, @"GUIDE", @"Hand Guide");
        RecoveryButton *disable = button(actions, @"DISABLE", @"Disable at Rest");
        NSArray *buttons = @[park, resume, guide, disable];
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
            if (access("STOP", F_OK) || !access("RESUME", F_OK))
                return 10;
            [@"" writeToFile:@"CAN_GUIDE" atomically:YES encoding:NSUTF8StringEncoding error:nil];
            guide.enabled = YES;
            [guide mouseDown:NSEvent.new];
            if (!access("GUIDE", F_OK))
                return 11;
            guide.confirmUntil = NSProcessInfo.processInfo.systemUptime + 3;
            [guide mouseDown:NSEvent.new];
            if (access("GUIDE", F_OK) || access("STOP", F_OK))
                return 12;
            [b mouseDown:NSEvent.new];
            return access("STOP", F_OK) || !access("GUIDE", F_OK);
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

                                       BOOL guiding = latched && access("GUIDE", F_OK) == 0;
                                       int count = 0;
                                       for (RecoveryButton *item in buttons) {
                                           item.enabled = latched && !guiding && !access(item.permission, F_OK);
                                           item.hidden = !item.enabled;
                                           if (!item.enabled)
                                               item.confirmUntil = 0;
                                           else
                                               count++;
                                       }
                                       actions.hidden = !count;
                                       int index = 0;
                                       for (RecoveryButton *item in buttons) {
                                           if (!item.enabled) continue;
                                           BOOL confirm = item.confirmUntil > NSProcessInfo.processInfo.systemUptime;
                                           item.title = confirm ? [item.caption stringByAppendingString:@"?"] : item.caption;
                                           CGFloat width = 356.0/count;
                                           item.frame = NSMakeRect(4 + index++ * width, 3, width, 40);
                                       }
                                       static int previous = -1;
                                       int state = guiding ? 2 : latched;
                                       if (previous != state) {
                                           previous = state;
                                           b.attributedTitle = [[NSAttributedString alloc]
                                               initWithString:guiding ? @"STOP GUIDE" : latched ? @"STOPPED" : @"STOP"
                                                   attributes:@{
                                                       NSFontAttributeName :
                                                           [NSFont systemFontOfSize:43
                                                                             weight:NSFontWeightHeavy],
                                                       NSForegroundColorAttributeName :
                                                           NSColor.whiteColor
                                                   }];
                                           b.layer.backgroundColor =
                                               [NSColor colorWithSRGBRed:latched && !guiding ? .55 : .88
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
