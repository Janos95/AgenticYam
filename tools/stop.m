// Standalone AppKit latch. A click in another foreground app must work on first press.
#import <Cocoa/Cocoa.h>
#import <fcntl.h>
#import <signal.h>
#import <sys/file.h>
#import <unistd.h>

static BOOL latched = NO;
static void stop(void) {
    latched = YES;
    int manual=open("MANUAL",O_CREAT|O_WRONLY|O_CLOEXEC,0600);
    if (manual>=0) close(manual);
    unlink("PARK"); unlink("RESUME"); unlink("CAN_PARK"); unlink("CAN_RESUME");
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
-(BOOL)acceptsFirstMouse:(NSEvent*)event {return YES;}
-(void)mouseDown:(NSEvent*)event {
    if (!self.enabled || !latched || access(self.resume?"CAN_RESUME":"CAN_PARK",F_OK)!=0) return;
    double now=NSProcessInfo.processInfo.systemUptime;
    if (self.confirmUntil>now && self.confirmUntil-now<3.6) {
        self.confirmUntil=0;
        if (rename("STOP",self.resume?"RESUME":"PARK")==0) latched=NO;
    } else {
        self.confirmUntil=now+4;
    }
}
@end

static NSTextField *label(NSView *view, NSRect rect, CGFloat size) {
    NSTextField *t = [NSTextField labelWithString:@""];
    t.frame = rect;
    t.alignment = NSTextAlignmentCenter;
    t.font = [NSFont systemFontOfSize:size weight:NSFontWeightSemibold];
    t.textColor = NSColor.whiteColor;
    [view addSubview:t];
    return t;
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
            initWithContentRect:NSMakeRect(NSMaxX(r) - 334, NSMaxY(r) - 290, 314, 248)
                      styleMask:NSWindowStyleMaskTitled | NSWindowStyleMaskNonactivatingPanel
                        backing:NSBackingStoreBuffered
                          defer:NO];
        window.title = @"YAM   •   Software stop";
        window.level = NSFloatingWindowLevel;
        window.hidesOnDeactivate = NO;
        window.movableByWindowBackground = YES;
        window.collectionBehavior = NSWindowCollectionBehaviorCanJoinAllSpaces |
                                    NSWindowCollectionBehaviorFullScreenAuxiliary;
        window.backgroundColor = [NSColor colorWithWhite:.11 alpha:1];
        NSTextField *status = label(window.contentView, NSMakeRect(6, 210, 302, 26), 15);
        StopButton *b = [[StopButton alloc] initWithFrame:NSMakeRect(12, 89, 290, 115)];
        b.bordered = NO;
        b.wantsLayer = YES;
        b.layer.cornerRadius = 16;
        b.layer.backgroundColor =
            [NSColor colorWithSRGBRed:.88 green:.025 blue:.065 alpha:1].CGColor;
        b.attributedTitle = [[NSAttributedString alloc]
            initWithString:@"STOP"
                attributes:@{
                    NSFontAttributeName : [NSFont systemFontOfSize:62 weight:NSFontWeightHeavy],
                    NSForegroundColorAttributeName : NSColor.whiteColor
                }];
        [window.contentView addSubview:b];
        ParkButton *park=[[ParkButton alloc] initWithFrame:NSMakeRect(12,40,132,40)];
        park.bezelStyle=NSBezelStyleRounded;
        park.title=@"Park";
        park.enabled=NO;
        [window.contentView addSubview:park];
        ParkButton *resume=[[ParkButton alloc] initWithFrame:NSMakeRect(145,40,158,40)];
        resume.bezelStyle=NSBezelStyleRounded;
        resume.resume=YES;
        resume.title=@"Resume";
        resume.enabled=NO;
        [window.contentView addSubview:resume];
        NSTextField *note = label(window.contentView, NSMakeRect(4, 11, 306, 21), 13);
        note.stringValue = @"Freezes motion • Keep power switch near";
        if (argc > 2 && !strcmp(argv[2], "--test")) {
            [b mouseDown:NSEvent.new];
            if(access("STOP", F_OK)!=0)return 3;
            park.enabled=YES;
            [park mouseDown:NSEvent.new];
            if(access("STOP", F_OK)!=0)return 4;
            [@"" writeToFile:@"CAN_PARK" atomically:YES encoding:NSUTF8StringEncoding error:nil];
            [park mouseDown:NSEvent.new];
            if(access("STOP", F_OK)!=0)return 5;
            park.confirmUntil=NSProcessInfo.processInfo.systemUptime+3;
            [park mouseDown:NSEvent.new];
            if(access("PARK",F_OK)!=0||access("STOP",F_OK)==0)return 6;
            [b mouseDown:NSEvent.new];
            if(access("STOP",F_OK)!=0||access("PARK",F_OK)==0)return 7;
            [@"" writeToFile:@"CAN_RESUME" atomically:YES encoding:NSUTF8StringEncoding error:nil];
            resume.enabled=YES;
            [resume mouseDown:NSEvent.new];
            if(access("STOP",F_OK)!=0)return 8;
            resume.confirmUntil=NSProcessInfo.processInfo.systemUptime+3;
            [resume mouseDown:NSEvent.new];
            if(access("RESUME",F_OK)!=0||access("STOP",F_OK)==0)return 9;
            [b mouseDown:NSEvent.new];
            return access("STOP",F_OK)!=0||access("RESUME",F_OK)==0;
        }
        [window makeKeyAndOrderFront:nil];
        [window orderFrontRegardless];
        [NSTimer
            scheduledTimerWithTimeInterval:.04
                                   repeats:YES
                                     block:^(NSTimer *timer) {
            if(access("STOP",F_OK)==0)latched=YES;
            if(latched && access("STOP",F_OK)!=0){
                if(access("PARK",F_OK)==0 || access("RESUME",F_OK)==0)latched=NO;
                else stop();
            }
            NSString *state=[NSString stringWithContentsOfFile:@"status" encoding:NSUTF8StringEncoding error:nil];
            BOOL canPark=latched && access("CAN_PARK",F_OK)==0;
            BOOL canResume=latched && access("CAN_RESUME",F_OK)==0;
            resume.enabled=canResume;
            if(!canResume)resume.confirmUntil=0;
            resume.title=resume.confirmUntil>NSProcessInfo.processInfo.systemUptime?@"Confirm Resume":@"Resume";
            park.enabled=canPark;
            if (!canPark) park.confirmUntil=0;
            BOOL confirm=park.confirmUntil>NSProcessInfo.processInfo.systemUptime;
            park.title=confirm?@"Confirm Park":@"Park";
            status.stringValue=latched?((canResume||canPark)?@"Held • Recheck passed":@"STOP • Latched"):(state.length?state:@"Idle");
            note.stringValue=(canPark||canResume)?@"Double-confirm only if the path is clear":@"Software only • Stay by power switch";
            if(window.isVisible){
                NSString *pulse=[NSString stringWithFormat:@"%f",NSProcessInfo.processInfo.systemUptime];
                [pulse writeToFile:@"heartbeat" atomically:YES encoding:NSUTF8StringEncoding error:nil];
            }
        }];
        [app run];
        stop();
    }
    return 0;
}
