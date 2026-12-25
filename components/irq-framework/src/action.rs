use core::{
    cell::{Cell, UnsafeCell},
    ptr,
    sync::atomic::AtomicBool,
};

use crate::{
    AutoEnable, BoxedIrqHandler, ConcurrentBoxedIrqHandler, CpuMask, IrqContext, IrqExecution,
    IrqPlacement, IrqRequest, IrqReturn, IrqScope, types::IrqHandler,
};

pub(crate) enum ActionHandler {
    NonReentrant(UnsafeCell<BoxedIrqHandler>),
    Concurrent(ConcurrentBoxedIrqHandler),
}

pub(crate) struct Action {
    pub(crate) id: u64,
    pub(crate) handler: ActionHandler,
    pub(crate) scope: IrqScope,
    pub(crate) placement: Cell<IrqPlacement>,
    pub(crate) execution: IrqExecution,
    pub(crate) enabled: AtomicBool,
    pub(crate) detached: AtomicBool,
    pub(crate) running: AtomicBool,
    pub(crate) pending_enable: Cell<CpuMask>,
    pub(crate) next: *mut Action,
}

impl Action {
    pub(crate) fn new(id: u64, request: &mut IrqRequest) -> Self {
        let handler = match request
            .handler
            .take()
            .expect("IRQ handler was already consumed")
        {
            IrqHandler::NonReentrant(handler) => {
                ActionHandler::NonReentrant(UnsafeCell::new(handler))
            }
            IrqHandler::Concurrent(handler) => ActionHandler::Concurrent(handler),
        };
        Self {
            id,
            handler,
            scope: request.scope,
            placement: Cell::new(request.placement),
            execution: request.execution,
            enabled: AtomicBool::new(request.auto_enable == AutoEnable::Yes),
            detached: AtomicBool::new(false),
            running: AtomicBool::new(false),
            pending_enable: Cell::new(CpuMask::empty()),
            next: ptr::null_mut(),
        }
    }

    pub(crate) fn call(&self, ctx: IrqContext) -> IrqReturn {
        match &self.handler {
            ActionHandler::NonReentrant(handler) => {
                // SAFETY: dispatch holds the exclusive non-reentrant run guard.
                let handler = unsafe { &mut *handler.get() };
                handler(ctx)
            }
            ActionHandler::Concurrent(handler) => handler(ctx),
        }
    }
}
