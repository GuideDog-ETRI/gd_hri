import ctypes as c, struct
z=c.CDLL('libzmq.so.5')
def fn(name,ret,*args):
 f=getattr(z,name);f.restype=ret;f.argtypes=args;return f
P,I,S,B=c.c_void_p,c.c_int,c.c_size_t,c.c_char_p
ctx=fn('zmq_ctx_new',P)(); sock=fn('zmq_socket',P,P,I);sink=sock(ctx,7);pub=sock(ctx,8)
assert fn('zmq_bind',I,P,B)(sink,b'tcp://127.0.0.1:*')==0
addr=c.create_string_buffer(256);size=S(256)
assert fn('zmq_getsockopt',I,P,I,P,c.POINTER(S))(sink,32,addr,c.byref(size))==0
assert fn('zmq_connect',I,P,B)(pub,addr.value)==0
send=fn('zmq_send',I,P,P,S,I);recv=fn('zmq_recv',I,P,P,S,I)
def transmit(text,clock):
 b=struct.pack('=f',1.5)+text.encode(); assert send(pub,b,len(b),0)==len(b); stamp=clock()
 data=c.create_string_buffer(len(b));assert recv(sink,data,len(b),0)==len(b) and data.raw==b
 return stamp
