#pragma once
#ifndef __XC__
#define unsafe
#endif
typedef unsigned chanend;
typedef unsigned streaming_chanend_t;
typedef unsigned port;
typedef unsigned timer;
#define REFERENCE_PARAM(type, name) type *name
#define NULLABLE_REFERENCE_PARAM(type, name) type *name
#define NULLABLE_RESOURCE(type, name) type name
#define ARRAY_OF_SIZE(type, name, size) type *name
#define NULLABLE_ARRAY_OF_SIZE(type, name, size) type *name
#define CLIENT_INTERFACE(type, name) unsigned name
#define SERVER_INTERFACE(type, name) unsigned name
