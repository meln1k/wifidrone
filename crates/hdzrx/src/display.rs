//! The picture in a window (winit + softbuffer): the receiver's threads write rows into a shared picture as they are
//! decoded and wake the window, which scales the picture to fit (keeping its shape), draws the OSD over it and shows
//! the status in its title.
//!
//! Keys: Esc or Q quits, F toggles full screen, O toggles the OSD.

use std::num::NonZeroU32;
use std::rc::Rc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

use winit::application::ApplicationHandler;
use winit::dpi::LogicalSize;
use winit::event::{ElementState, KeyEvent, WindowEvent};
use winit::event_loop::{ActiveEventLoop, EventLoop, EventLoopProxy};
use winit::keyboard::{Key, NamedKey};
use winit::window::{Fullscreen, Window, WindowId};

use hdz::Osd;

use crate::osd::Font;

struct Shown {
    rgbx: Vec<u8>,
    w: usize,
    h: usize,
    /// width over height to show the picture at (the VTX may say 16:9); None: its own pixels' shape
    aspect: Option<f32>,
    osd: Option<Osd>,
    title: String,
}

/// What the receiver's threads hand the window. Any thread.
pub struct Screen {
    shown: Mutex<Shown>,
    proxy: Mutex<Option<EventLoopProxy<()>>>,
    closed: AtomicBool,
}

impl Screen {
    pub fn new() -> Arc<Screen> {
        Arc::new(Screen {
            shown: Mutex::new(Shown {
                rgbx: Vec::new(),
                w: 0,
                h: 0,
                aspect: None,
                osd: None,
                title: "hdzrx".into(),
            }),
            proxy: Mutex::new(None),
            closed: AtomicBool::new(false),
        })
    }

    /// Lines y0..y1 of a w × h picture, `rows` holding just those lines. Another size than the last: black until the
    /// rest of it comes.
    pub fn rows(&self, w: usize, h: usize, y0: usize, y1: usize, rows: &[u8]) {
        {
            let mut s = self.shown.lock().unwrap();
            if (s.w, s.h) != (w, h) {
                s.rgbx.clear();
                s.rgbx.resize(w * h * 4, 0);
                (s.w, s.h) = (w, h);
            }
            s.rgbx[y0 * w * 4..y1 * w * 4].copy_from_slice(&rows[..(y1 - y0) * w * 4]);
        }
        self.wake();
    }

    /// The OSD over the picture (None: none). Copied only when it changed.
    pub fn set_osd(&self, osd: Option<&Osd>) {
        let mut s = self.shown.lock().unwrap();
        match (osd, &mut s.osd) {
            (Some(o), Some(shown)) if o.serial == shown.serial => {}
            (Some(o), shown) => *shown = Some(o.clone()),
            (None, shown) => *shown = None,
        }
    }

    pub fn set_aspect(&self, aspect: Option<f32>) {
        self.shown.lock().unwrap().aspect = aspect;
    }

    pub fn set_title(&self, title: String) {
        let mut s = self.shown.lock().unwrap();
        if s.title != title {
            s.title = title;
            drop(s);
            self.wake();
        }
    }

    /// The window closes (the receiver ended).
    pub fn close(&self) {
        self.closed.store(true, Ordering::Relaxed);
        self.wake();
    }

    fn wake(&self) {
        if let Some(p) = &*self.proxy.lock().unwrap() {
            let _ = p.send_event(());
        }
    }
}

/// Runs the window on this (the main) thread until it is closed or `screen.close()` is called.
pub fn run(screen: Arc<Screen>) -> anyhow::Result<()> {
    let event_loop = EventLoop::new()?;
    *screen.proxy.lock().unwrap() = Some(event_loop.create_proxy());
    let mut app = App {
        screen: screen.clone(),
        win: None,
        font: Font::builtin(),
        osd_on: true,
        osd: None,
        scratch: Vec::new(),
    };
    let r = event_loop.run_app(&mut app);
    screen.closed.store(true, Ordering::Relaxed);
    *screen.proxy.lock().unwrap() = None;
    Ok(r?)
}

struct Win {
    window: Rc<Window>,
    surface: softbuffer::Surface<Rc<Window>, Rc<Window>>,
    title: String,
}

struct App {
    screen: Arc<Screen>,
    win: Option<Win>,
    font: Font,
    osd_on: bool,
    /// the OSD drawn, copied out of the lock
    osd: Option<Osd>,
    scratch: Vec<u8>,
}

impl ApplicationHandler<()> for App {
    fn resumed(&mut self, el: &ActiveEventLoop) {
        if self.win.is_some() {
            return;
        }
        let attrs = Window::default_attributes()
            .with_title("hdzrx")
            .with_inner_size(LogicalSize::new(960.0, 720.0));
        let window = Rc::new(el.create_window(attrs).expect("a window"));
        let context = softbuffer::Context::new(window.clone()).expect("a softbuffer context");
        let surface =
            softbuffer::Surface::new(&context, window.clone()).expect("a softbuffer surface");
        self.win = Some(Win {
            window,
            surface,
            title: String::new(),
        });
    }

    fn user_event(&mut self, el: &ActiveEventLoop, _: ()) {
        if self.screen.closed.load(Ordering::Relaxed) {
            el.exit();
        } else if let Some(w) = &self.win {
            w.window.request_redraw();
        }
    }

    fn window_event(&mut self, el: &ActiveEventLoop, _: WindowId, event: WindowEvent) {
        match event {
            WindowEvent::CloseRequested => el.exit(),
            WindowEvent::KeyboardInput {
                event:
                    KeyEvent {
                        logical_key,
                        state: ElementState::Pressed,
                        ..
                    },
                ..
            } => match logical_key.as_ref() {
                Key::Named(NamedKey::Escape) | Key::Character("q") => el.exit(),
                Key::Character("f") => {
                    if let Some(w) = &self.win {
                        let full = w
                            .window
                            .fullscreen()
                            .is_none()
                            .then_some(Fullscreen::Borderless(None));
                        w.window.set_fullscreen(full);
                    }
                }
                Key::Character("o") => {
                    self.osd_on = !self.osd_on;
                    if let Some(w) = &self.win {
                        w.window.request_redraw();
                    }
                }
                _ => {}
            },
            WindowEvent::Resized(_) => {
                if let Some(w) = &self.win {
                    w.window.request_redraw();
                }
            }
            WindowEvent::RedrawRequested => self.redraw(),
            _ => {}
        }
    }
}

impl App {
    fn redraw(&mut self) {
        let Some(win) = &mut self.win else { return };
        let size = win.window.inner_size();
        let (Some(sw), Some(sh)) = (NonZeroU32::new(size.width), NonZeroU32::new(size.height))
        else {
            return;
        };
        // the picture and its OSD, out of the lock first: the decoder must not wait for the scaling
        let (w, h, aspect) = {
            let s = self.screen.shown.lock().unwrap();
            if win.title != s.title {
                win.window.set_title(&s.title);
                win.title = s.title.clone();
            }
            self.scratch.clear();
            self.scratch.extend_from_slice(&s.rgbx);
            self.osd = if self.osd_on { s.osd.clone() } else { None };
            (s.w, s.h, s.aspect)
        };
        if let Some(o) = &self.osd {
            self.font.draw(o, &mut self.scratch, w, h);
        }
        win.surface.resize(sw, sh).expect("resize the surface");
        let mut buf = win.surface.buffer_mut().expect("the surface's buffer");
        buf.fill(0);
        let (sw, sh) = (sw.get() as usize, sh.get() as usize);
        if w > 0 && h > 0 {
            let shape = aspect.unwrap_or(w as f32 / h as f32);
            let (dw, dh) = if sw as f32 / sh as f32 > shape {
                (((sh as f32 * shape) as usize).max(1), sh)
            } else {
                (sw, ((sw as f32 / shape) as usize).max(1))
            };
            let (x0, y0) = ((sw - dw) / 2, (sh - dh) / 2);
            let xs: Vec<usize> = (0..dw).map(|x| x * w / dw).collect();
            for y in 0..dh {
                let src = &self.scratch[(y * h / dh) * w * 4..][..w * 4];
                let dst = &mut buf[(y0 + y) * sw + x0..][..dw];
                for (d, &sx) in dst.iter_mut().zip(&xs) {
                    let p = &src[sx * 4..sx * 4 + 3];
                    *d = (p[0] as u32) << 16 | (p[1] as u32) << 8 | p[2] as u32;
                }
            }
        }
        buf.present().expect("present the picture");
    }
}
