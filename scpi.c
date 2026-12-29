// SPDX-License-Identifier: MIT
// scpi.c - Copyright (c) 2026 - André M Maree / KSS Technologies (Pty) Ltd. See include/scpi.h.
//
// The matcher (match_mn, parse_pat, split_hdr, match_path), the header/query split and the one-line reply rule are the
// testbed's (ate-esp-testbed jig/main/scpi.c 0.5.1.136). New here: parameters are split and checked against the table.

#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include "scpi.h"

#define NODE_N		8									// header nodes
#define NODE_LEN	28									// one mnemonic

// ######################################### state #################################################

typedef struct { int Code; char acMsg[scpiERR_MSG]; } scpi_err_t;
typedef struct {
	scpi_err_t asErr[scpiERR_DEPTH_MAX];
	uint8_t nErr;
	uint8_t Esr, Ese, Sre;
	uint16_t QuesEna, OperEna;
	uint16_t QuesEvt, OperEvt;							// SCPI-99 event registers (latched condition bits)
} scpi_chan_t;

extern const scpi_table_t sScpiIeee;					// scpi_ieee.c

static scpi_cfg_t sCfg = { .ErrDepth = 16, .nChan = 1 };
static scpi_chan_t asChan[scpiCHAN_MAX];
static const scpi_table_t * apTab[scpiTAB_MAX];
static int nTab;

static scpi_chan_t * psCh(int Chan) { return &asChan[(Chan >= 0 && Chan < sCfg.nChan) ? Chan : 0]; }

int xScpiStart(const scpi_cfg_t * psCfg) {
	if (psCfg == NULL || psCfg->ChanLast < psCfg->ChanFirst || psCfg->ChanLast - psCfg->ChanFirst >= scpiCLIST_MAX)
		return -1;
	sCfg = *psCfg;
	if (sCfg.ErrDepth == 0 || sCfg.ErrDepth > scpiERR_DEPTH_MAX) sCfg.ErrDepth = sCfg.ErrDepth ? scpiERR_DEPTH_MAX : 16;
	if (sCfg.nChan == 0 || sCfg.nChan > scpiCHAN_MAX) sCfg.nChan = sCfg.nChan ? scpiCHAN_MAX : 1;
	memset(asChan, 0, sizeof(asChan));
	for (int i = 0; i < scpiCHAN_MAX; ++i) asChan[i].Ese = 0xFF;	// testbed default: every ESR bit reaches ESB
	nTab = 0;
	apTab[nTab++] = &sScpiIeee;							// the kernel first: the first match wins
	return 0;
}

const scpi_cfg_t * psScpiCfg(void) { return &sCfg; }

int xScpiAdd(const scpi_table_t * psTab) {
	if (psTab == NULL || nTab >= scpiTAB_MAX) return -1;
	apTab[nTab++] = psTab;
	return 0;
}

// ######################################### errors ################################################

const char * pcScpiStdErr(int Code) {
	switch (Code) {
	case 0:    return "No error";
	case -100: return "Command error";
	case -102: return "Syntax error";
	case -103: return "Invalid separator";
	case -104: return "Data type error";
	case -108: return "Parameter not allowed";
	case -109: return "Missing parameter";
	case -113: return "Undefined header";
	case -131: return "Invalid suffix";
	case -200: return "Execution error";
	case -221: return "Settings conflict";
	case -222: return "Data out of range";
	case -224: return "Illegal parameter value";
	case -241: return "Hardware missing";
	case -350: return "Queue overflow";
	case -363: return "Input buffer overrun";
	default:   return "Error";
	}
}

void vScpiError(scpi_t * psCtx, int Code, const char * pcMsg) {
	scpi_chan_t * c = psCh(psCtx ? psCtx->Chan : 0);
	if (Code <= -100 && Code > -200)		c->Esr |= scpiESR_CME;	// IEEE 488.2: command error
	else if (Code <= -200 && Code > -300)	c->Esr |= scpiESR_EXE;	// execution error
	else if (Code <= -400)					c->Esr |= scpiESR_QYE;	// query error
	else if (Code != 0)						c->Esr |= scpiESR_DDE;	// -300.. and device-specific (> 0)
	int Depth = sCfg.ErrDepth;
	if (c->nErr >= Depth) {								// SCPI-99 21.8.1: the last entry becomes -350
		c->asErr[Depth - 1].Code = -350;
		snprintf(c->asErr[Depth - 1].acMsg, scpiERR_MSG, "%s", pcScpiStdErr(-350));
		return;
	}
	c->asErr[c->nErr].Code = Code;
	snprintf(c->asErr[c->nErr].acMsg, scpiERR_MSG, "%s", (pcMsg && *pcMsg) ? pcMsg : pcScpiStdErr(Code));
	++c->nErr;
}

int xScpiErrPop(int Chan, int * pCode, char * pcMsg, int Len) {
	scpi_chan_t * c = psCh(Chan);
	if (c->nErr == 0) {
		if (pCode) *pCode = 0;
		if (pcMsg && Len > 0) snprintf(pcMsg, Len, "%s", pcScpiStdErr(0));
		return 0;
	}
	if (pCode) *pCode = c->asErr[0].Code;
	if (pcMsg && Len > 0) snprintf(pcMsg, Len, "%s", c->asErr[0].acMsg);
	memmove(c->asErr, c->asErr + 1, (size_t) (c->nErr - 1) * sizeof(c->asErr[0]));
	--c->nErr;
	return 1;
}

int xScpiErrCount(int Chan) { return psCh(Chan)->nErr; }
void vScpiErrClear(int Chan) { psCh(Chan)->nErr = 0; }

// ######################################### status ################################################

uint8_t u8ScpiEsr(int Chan, bool bClear) { scpi_chan_t * c = psCh(Chan); uint8_t v = c->Esr; if (bClear) c->Esr = 0; return v; }
void vScpiEsrOr(int Chan, uint8_t Bits) { psCh(Chan)->Esr |= Bits; }
void vScpiEseSet(int Chan, uint8_t v) { psCh(Chan)->Ese = v; }
uint8_t u8ScpiEse(int Chan) { return psCh(Chan)->Ese; }
void vScpiSreSet(int Chan, uint8_t v) { psCh(Chan)->Sre = v & ~0x40; }	// bit 6 (MSS) cannot be enabled
uint8_t u8ScpiSre(int Chan) { return psCh(Chan)->Sre; }
void vScpiQuesEnaSet(int Chan, uint16_t v) { psCh(Chan)->QuesEna = v; }
uint16_t u16ScpiQuesEna(int Chan) { return psCh(Chan)->QuesEna; }
void vScpiOperEnaSet(int Chan, uint16_t v) { psCh(Chan)->OperEna = v; }
uint16_t u16ScpiOperEna(int Chan) { return psCh(Chan)->OperEna; }

// The condition is sampled at each status read: a bit that is set now is latched into the event register. A device
// event shorter than the time between two reads needs vScpiStatEvent.
static void vLatch(scpi_chan_t * c) {
	if (sCfg.pfOper) c->OperEvt |= (uint16_t) (sCfg.pfOper() & 0x7FFF);
	if (sCfg.pfQues) c->QuesEvt |= (uint16_t) (sCfg.pfQues() & 0x7FFF);
}

uint16_t u16ScpiOperEvt(int Chan, bool bClear) {
	scpi_chan_t * c = psCh(Chan);
	vLatch(c);
	uint16_t v = c->OperEvt;
	if (bClear) c->OperEvt = 0;
	return v;
}

uint16_t u16ScpiQuesEvt(int Chan, bool bClear) {
	scpi_chan_t * c = psCh(Chan);
	vLatch(c);
	uint16_t v = c->QuesEvt;
	if (bClear) c->QuesEvt = 0;
	return v;
}

void vScpiStatEvent(uint16_t Oper, uint16_t Ques) {
	for (int i = 0; i < scpiCHAN_MAX; ++i) {
		asChan[i].OperEvt |= Oper & 0x7FFF;
		asChan[i].QuesEvt |= Ques & 0x7FFF;
	}
}

void vScpiStatClear(int Chan) { scpi_chan_t * c = psCh(Chan); c->OperEvt = 0; c->QuesEvt = 0; }

// SCPI-99 9.2: the QUES / OPER summary bits are the event register AND its enable register (S1a used the condition).
uint8_t u8ScpiStb(int Chan) {
	scpi_chan_t * c = psCh(Chan);
	vLatch(c);
	uint8_t Stb = 0;
	if (c->nErr) Stb |= 0x04;							// EAV: error/event queue not empty
	if (c->QuesEvt & c->QuesEna) Stb |= 0x08;
	if (c->Esr & c->Ese) Stb |= 0x20;					// ESB
	if (c->OperEvt & c->OperEna) Stb |= 0x80;
	if (Stb & c->Sre) Stb |= 0x40;						// MSS
	return Stb;
}

// ######################################### replies ###############################################

void vScpiReply(scpi_t * x, const char * pcFmt, ...) {
	va_list ap;
	va_start(ap, pcFmt);
	x->nReply = vsnprintf(x->caReply, sizeof(x->caReply), pcFmt, ap);
	va_end(ap);
	if (x->nReply < 0) x->nReply = 0;
	if (x->nReply >= (int) sizeof(x->caReply)) x->nReply = (int) sizeof(x->caReply) - 1;
}

void vScpiReplyAdd(scpi_t * x, const char * pcFmt, ...) {
	int Room = (int) sizeof(x->caReply) - x->nReply;
	if (Room <= 1) return;
	va_list ap;
	va_start(ap, pcFmt);
	int n = vsnprintf(x->caReply + x->nReply, Room, pcFmt, ap);
	va_end(ap);
	if (n > 0) x->nReply += (n < Room) ? n : Room - 1;
}

// IEEE 488.2 definite-length block: "#<d><len>" + bytes + NL straight to the transport (bytes may hold NL).
int xScpiReplyBlock(scpi_t * x, const void * p, int n) {
	if (x->pfWrite == NULL || n < 0) return -1;
	char Hdr[16];
	int d = snprintf(Hdr + 2, sizeof(Hdr) - 2, "%d", n);
	Hdr[0] = '#';
	Hdr[1] = (char) ('0' + d);
	int Total = x->pfWrite(Hdr, d + 2, x->pvUd);
	if (n) Total += x->pfWrite(p, n, x->pvUd);
	Total += x->pfWrite("\n", 1, x->pvUd);
	x->nReply = 0;
	x->bReplied = true;
	return Total;
}

// ######################################### matcher (testbed) #####################################

typedef struct { char acText[NODE_LEN]; bool bOpt; } node_t;

static void vSkipWs(char ** pp) { while (**pp == ' ' || **pp == '\t') ++*pp; }
static void vSkipWsC(const char ** pp) { while (**pp == ' ' || **pp == '\t') ++*pp; }

// UPPERCASE = short form (mandatory); a lowercase run = long-form rest, all or nothing (SCPI-99 6.2.1).
static bool bMatchMn(const char * pcPat, const char * pcIn) {
	const char * p = pcPat, * s = pcIn;
	while (*p) {
		unsigned char pc = (unsigned char) *p;
		if (pc >= 'a' && pc <= 'z') {
			const char * q = p;
			while (*q >= 'a' && *q <= 'z') ++q;
			const char * t = s;
			bool bAll = true;
			for (const char * r = p; r < q; ++r, ++t)
				if (toupper((unsigned char) *t) != toupper((unsigned char) *r)) { bAll = false; break; }
			if (bAll) s = t;
			p = q;
			continue;
		}
		if (toupper((unsigned char) *s) != toupper(pc)) return false;
		++s;
		++p;
	}
	return *s == 0;
}

static int xParsePat(const char * pcPat, node_t * n, int Max) {
	int nn = 0;
	const char * p = pcPat;
	while (*p && nn < Max) {
		n[nn].bOpt = false;
		int i = 0;
		if (*p == '[') {
			++p;
			if (*p == ':') ++p;
			n[nn].bOpt = true;
			while (*p && *p != ']' && i < NODE_LEN - 1) n[nn].acText[i++] = *p++;
			while (i > 0 && n[nn].acText[i - 1] == ':') --i;
			if (*p == ']') ++p;
		} else {
			while (*p && *p != ':' && *p != '[' && i < NODE_LEN - 1) n[nn].acText[i++] = *p++;
		}
		n[nn].acText[i] = 0;
		if (*p == ':') ++p;
		if (n[nn].acText[0]) ++nn;
	}
	return nn;
}

static int xSplitHdr(const char * pcHdr, char In[][NODE_LEN], int Max) {	// reads the header only
	int ni = 0;
	const char * p = pcHdr;
	while (*p && ni < Max) {
		vSkipWsC(&p);
		if (*p == 0) break;
		int i = 0;
		while (*p && *p != ':' && i < NODE_LEN - 1) { if (*p != ' ' && *p != '\t') In[ni][i++] = *p; ++p; }
		In[ni][i] = 0;
		if (In[ni][0]) ++ni;
		if (*p == ':') ++p;
	}
	return ni;
}

static bool bMatchPath(const char * pcPat, const char * pcHdr) {
	node_t Pn[NODE_N];
	char In[NODE_N][NODE_LEN];
	int np = xParsePat(pcPat, Pn, NODE_N), ni = xSplitHdr(pcHdr, In, NODE_N), i = 0, j = 0;
	while (i < np) {
		if (j < ni && bMatchMn(Pn[i].acText, In[j])) { ++i; ++j; }
		else if (Pn[i].bOpt) ++i;
		else return false;
	}
	return j == ni;
}

static const scpi_cmd_t * psFind(const char * pcHdr, bool bQuery) {
	for (int t = 0; t < nTab; ++t)
		for (int i = 0; i < apTab[t]->nCmd; ++i) {
			const scpi_cmd_t * c = &apTab[t]->psCmd[i];
			if ((bQuery ? c->pfQry : c->pfSet) == NULL) continue;
			if (bMatchPath(c->pcPath, pcHdr)) return c;
		}
	return NULL;
}

// ######################################### parameters ############################################

// Split the parameter text into tokens. Quoted strings and "(...)" keep their commas. Returns 0 or a SCPI error:
// -108 more tokens than nMax, -109 an empty token, -103 junk after a token, -102 an open quote or parenthesis.
static int xSplitPar(char * p, char ** apT, bool * abQ, int nMax, int * pn) {
	int n = 0;
	*pn = 0;
	vSkipWs(&p);
	if (*p == 0) return 0;
	for (;;) {
		vSkipWs(&p);
		if (*p == 0 || *p == ',') return -109;
		if (n >= nMax) return -108;
		char * s = p, * e;
		bool bQ = false;
		if (*p == '"' || *p == '\'') {					// a doubled quote inside a string is not supported
			char q = *p++;
			s = p;
			while (*p && *p != q) ++p;
			if (*p != q) return -102;
			e = p++;
			bQ = true;
		} else if (*p == '(') {
			int d = 0;
			for (; *p; ++p) { if (*p == '(') ++d; else if (*p == ')' && --d == 0) { ++p; break; } }
			if (d) return -102;
			e = p;
		} else {
			while (*p && *p != ',') ++p;
			e = p;
			while (e > s && (e[-1] == ' ' || e[-1] == '\t')) --e;
		}
		vSkipWs(&p);
		char Sep = *p;									// read before the token is terminated (may be the same byte)
		*e = 0;
		apT[n] = s;
		abQ[n] = bQ;
		++n;
		if (Sep == 0) break;
		if (Sep != ',') return -103;
		++p;
	}
	*pn = n;
	return 0;
}

// SI prefix + base unit, e.g. "MV", "UA", "KHZ", "MS" (milli) or "MHZ"/"MOHM" (mega, SCPI-99 7.7.3). -131 if unknown.
static int xSuffix(const char * pcSfx, const char * pcUnit, double * pMul) {
	size_t ls = strlen(pcSfx), lu = pcUnit ? strlen(pcUnit) : 0;
	if (pcUnit == NULL || ls < lu || strcasecmp(pcSfx + ls - lu, pcUnit) != 0) return -131;
	size_t lp = ls - lu;
	if (lp == 0) { *pMul = 1.0; return 0; }
	if (lp == 2 && strncasecmp(pcSfx, "MA", 2) == 0 && (strcasecmp(pcUnit, "HZ") == 0 || strcasecmp(pcUnit, "OHM") == 0)) {
		*pMul = 1e6; return 0;							// "MAHZ" mega-hertz (SCPI spelling), rare
	}
	if (lp != 1) return -131;
	switch (toupper((unsigned char) pcSfx[0])) {
	case 'N': *pMul = 1e-9; return 0;
	case 'U': *pMul = 1e-6; return 0;
	case 'M': *pMul = (strcasecmp(pcUnit, "HZ") == 0 || strcasecmp(pcUnit, "OHM") == 0) ? 1e6 : 1e-3; return 0;
	case 'K': *pMul = 1e3; return 0;
	case 'G': *pMul = 1e9; return 0;
	default:  return -131;
	}
}

static int xNumber(const scpi_par_t * d, const char * t, double * pv) {
	if (d->Flags & scpiPF_MMD) {
		if (bMatchMn("MINimum", t)) { *pv = d->Min; return 0; }
		if (bMatchMn("MAXimum", t)) { *pv = d->Max; return 0; }
		if (bMatchMn("DEFault", t)) { *pv = d->Def; return 0; }
	}
	char * End = NULL;
	double v = strtod(t, &End);
	if (End == t || !isfinite(v)) return -104;
	while (*End == ' ' || *End == '\t') ++End;
	if (*End) {
		double Mul;
		int e = xSuffix(End, d->pcUnit, &Mul);
		if (e) return e;
		v *= Mul;
		if (!isfinite(v)) return -104;
	}
	if (d->Min < d->Max && (v < d->Min || v > d->Max)) return -222;
	*pv = v;
	return 0;
}

// "(@1,3:5)": channel numbers ChanFirst..ChanLast, ranges either way. -104 not a list, -222 out of range or
// malformed, -221 a channel pfChanOK refuses.
static int xChanList(const char * t, uint32_t * pMask) {
	uint32_t m = 0;
	const char * p = t;
	if (*p++ != '(') return -104;
	while (*p == ' ') ++p;
	if (*p++ != '@') return -104;
	while (*p && *p != ')') {
		while (*p == ' ' || *p == ',') ++p;
		if (*p == ')') break;
		char * End = NULL;
		long a = strtol(p, &End, 10), b;
		if (End == p) return -222;
		p = End;
		while (*p == ' ') ++p;
		b = a;
		if (*p == ':') {
			++p;
			b = strtol(p, &End, 10);
			if (End == p) return -222;
			p = End;
		}
		if (a > b) { long s = a; a = b; b = s; }
		for (long c = a; c <= b; ++c) {
			if (c < sCfg.ChanFirst || c > sCfg.ChanLast) return -222;
			if (sCfg.pfChanOK && !sCfg.pfChanOK((int) c)) return -221;
			m |= 1UL << (c - sCfg.ChanFirst);
		}
		while (*p == ' ') ++p;
	}
	if (*p != ')') return -222;
	*pMask = m;
	return 0;
}

static int xValue(const scpi_par_t * d, const char * t, bool bQuoted, scpi_val_t * v) {
	double r;
	int e;
	switch (d->Type) {
	case scpiT_INT:
		if (bQuoted) return -104;
		if ((e = xNumber(d, t, &r))) return e;
		v->i = (int32_t) lround(r);
		return 0;
	case scpiT_REAL:
		if (bQuoted) return -104;
		if ((e = xNumber(d, t, &r))) return e;
		v->d = r;
		return 0;
	case scpiT_BOOL:
		if (bQuoted) return -104;
		if (strcasecmp(t, "ON") == 0) { v->i = 1; return 0; }
		if (strcasecmp(t, "OFF") == 0) { v->i = 0; return 0; }
		{	char * End = NULL;
			double n = strtod(t, &End);
			if (End == t || *End) return -104;
			v->i = (lround(n) != 0); }
		return 0;
	case scpiT_KW:
		if (bQuoted) return -104;
		for (int i = 0; d->ppcKw && d->ppcKw[i]; ++i)
			if (bMatchMn(d->ppcKw[i], t)) { v->i = i; return 0; }
		return -224;
	case scpiT_STR:
		v->s = t;
		return 0;
	case scpiT_CLIST:
		if (bQuoted) return -104;
		return xChanList(t, &v->mask);
	default:
		return -104;
	}
}

static void vDefault(const scpi_par_t * d, scpi_val_t * v) {
	switch (d->Type) {
	case scpiT_REAL:	v->d = d->Def; break;
	case scpiT_STR:		v->s = NULL; break;
	case scpiT_CLIST:	v->mask = 0; break;
	default:			v->i = (int32_t) lround(d->Def); break;
	}
}

bool bScpiGiven(const scpi_t * x, int i) { return i >= 0 && i < 32 && (x->Given >> i) & 1; }
int xScpiChanNum(int Bit) { return sCfg.ChanFirst + Bit; }

// ######################################### dispatch ##############################################

static bool bLocalOK(const scpi_cmd_t * c) { return c && (c->Flags & scpiCF_LOCAL_OK); }

static void vOneMsg(scpi_t * x, char * pcMsg) {
	vSkipWs(&pcMsg);
	if (*pcMsg == 0) return;
	char * pcHdr = pcMsg, * p = pcMsg;
	int q = 0;
	x->bQuery = false;
	while (*p) {										// header ends at '?' or white space
		if (*p == '"' || *p == '\'') q = q ? 0 : *p;
		else if (!q && *p == '?') { x->bQuery = true; *p++ = 0; break; }
		else if (!q && (*p == ' ' || *p == '\t')) { *p++ = 0; break; }
		++p;
	}
	vSkipWs(&p);
	if (!x->bQuery && *p == '?') { vScpiError(x, -102, NULL); return; }	// "HDR ?": not a query, no reply owed
	x->pcArgs = p;
	x->nReply = 0;
	x->caReply[0] = 0;
	x->bReplied = false;
	x->Given = 0;
	const scpi_cmd_t * c = x->psCmd = psFind(pcHdr, x->bQuery);
	if (c == NULL) vScpiError(x, -113, NULL);
	else if (sCfg.pfGate && !sCfg.pfGate(c, x->bQuery) && !bLocalOK(c)) vScpiError(x, -221, NULL);
	else {
		const scpi_par_t * pd = x->bQuery ? c->psQry : c->psSet;
		int nd = x->bQuery ? c->nQry : c->nSet;
		char * apT[scpiPAR_MAX];
		bool abQ[scpiPAR_MAX];
		scpi_val_t aV[scpiPAR_MAX];
		int nt = 0, e = xSplitPar(p, apT, abQ, nd < scpiPAR_MAX ? nd : scpiPAR_MAX, &nt);
		for (int i = 0; e == 0 && i < nd && i < scpiPAR_MAX; ++i) {
			if (i < nt) {
				e = xValue(&pd[i], apT[i], abQ[i], &aV[i]);
				if (e == 0) x->Given |= 1UL << i;
			} else if (pd[i].Flags & scpiPF_OPT) vDefault(&pd[i], &aV[i]);
			else e = -109;
		}
		if (e) vScpiError(x, e, NULL);
		else {
			e = (x->bQuery ? c->pfQry : c->pfSet)(x, aV, nd);
			if (e < 0) { vScpiError(x, e, NULL); x->nReply = 0; }	// a failed query replies with an empty line
		}
	}
	// One reply line per query unit, always: the handler's text, or empty when it failed (the error is queued).
	// ONE write per line: with TCP_NODELAY a separate NL would leave as a second segment (testbed MIG-12).
	if (x->bQuery && x->pfWrite && !x->bReplied) {
		int n = x->nReply > 0 ? x->nReply : 0;
		if (n < (int) sizeof(x->caReply)) {
			x->caReply[n] = '\n';
			x->pfWrite(x->caReply, n + 1, x->pvUd);
			x->caReply[n] = 0;
		} else {
			x->pfWrite(x->caReply, n, x->pvUd);
			x->pfWrite("\n", 1, x->pvUd);
		}
	}
}

// ';' separates program messages; a ';' inside quotes does not.
static char * pcSplitSemi(char ** ppRest) {
	char * p = *ppRest;
	if (p == NULL || *p == 0) return NULL;
	int q = 0;
	char * s = p;
	while (*p) {
		if (*p == '"' || *p == '\'') q = q ? 0 : *p;
		else if (*p == ';' && !q) { *p++ = 0; break; }
		++p;
	}
	*ppRest = p;
	while (*s == ' ' || *s == '\t') ++s;
	return *s ? s : NULL;
}

void vScpiExec(scpi_t * x, char * pcLine) {
	char * pcRest = pcLine, * pcMsg;
	while ((pcMsg = pcSplitSemi(&pcRest)) != NULL) vOneMsg(x, pcMsg);
}

// ######################################### help, reference, secret ##############################

int xScpiHelpStream(scpi_t * x) {						// "PATH,PATH?,..." in one line, any length
	if (x == NULL || x->pfWrite == NULL) return -1;
	char Buf[256];
	int n = 0, Total = 0;
	bool bFirst = true;
	for (int t = 0; t < nTab; ++t)
		for (int i = 0; i < apTab[t]->nCmd; ++i) {
			const scpi_cmd_t * c = &apTab[t]->psCmd[i];
			for (int f = 0; f < 2; ++f) {				// set form, then query form
				if ((f ? c->pfQry : c->pfSet) == NULL) continue;
				char Item[96];
				int k = snprintf(Item, sizeof(Item), "%s%s%s", bFirst ? "" : ",", c->pcPath, f ? "?" : "");
				if (k >= (int) sizeof(Item)) k = (int) sizeof(Item) - 1;
				if (n + k > (int) sizeof(Buf)) { x->pfWrite(Buf, n, x->pvUd); Total += n; n = 0; }
				memcpy(Buf + n, Item, (size_t) k);
				n += k;
				bFirst = false;
			}
		}
	if (n) { x->pfWrite(Buf, n, x->pvUd); Total += n; }
	x->pfWrite("\n", 1, x->pvUd);
	x->nReply = 0;
	x->bReplied = true;
	return Total + 1;
}

static const char * const apcType[] = { "", "int", "real", "bool", "keyword", "string", "channel list" };

// Bounded append: k never passes Len - 1, so the size given to snprintf is never negative (a truncated text stays a
// truncated text, never a buffer overrun). Help texts and names must not contain a '"' (not escaped).
typedef struct { char * b; int Len, k; } jbuf_t;

static void vJ(jbuf_t * j, const char * pcFmt, ...) __attribute__((format(printf, 2, 3)));
static void vJ(jbuf_t * j, const char * pcFmt, ...) {
	if (j->k >= j->Len - 1) return;
	va_list ap;
	va_start(ap, pcFmt);
	int r = vsnprintf(j->b + j->k, (size_t) (j->Len - j->k), pcFmt, ap);
	va_end(ap);
	if (r > 0) j->k = (j->k + r < j->Len - 1) ? j->k + r : j->Len - 1;
}

static void vJsonPar(jbuf_t * j, const scpi_par_t * d, int n) {
	vJ(j, "[");
	for (int i = 0; i < n; ++i) {
		vJ(j, "%s{\"name\":\"%s\",\"type\":\"%s\",\"opt\":%d,\"mmd\":%d,\"unit\":\"%s\",\"min\":%g,\"max\":%g,\"def\":%g",
			i ? "," : "", d[i].pcName ? d[i].pcName : "", d[i].Type < 7 ? apcType[d[i].Type] : "?", (d[i].Flags & scpiPF_OPT) != 0,
			(d[i].Flags & scpiPF_MMD) != 0, d[i].pcUnit ? d[i].pcUnit : "", d[i].Min, d[i].Max, d[i].Def);
		if (d[i].ppcKw) {
			vJ(j, ",\"kw\":[");
			for (int w = 0; d[i].ppcKw[w]; ++w) vJ(j, "%s\"%s\"", w ? "," : "", d[i].ppcKw[w]);
			vJ(j, "]");
		}
		vJ(j, "}");
	}
	vJ(j, "]");
}

// The tables as JSON, one command at a time to pfWrite: input for the generated command reference (host build).
int xScpiDumpJson(int (*pfWrite)(const void * p, int n, void * pvUd), void * pvUd) {
	if (pfWrite == NULL) return -1;
	char b[1536];
	int Total = pfWrite("[", 1, pvUd);
	bool bFirst = true;
	for (int t = 0; t < nTab; ++t)
		for (int i = 0; i < apTab[t]->nCmd; ++i) {
			const scpi_cmd_t * c = &apTab[t]->psCmd[i];
			jbuf_t j = { b, (int) sizeof(b), 0 };
			vJ(&j, "%s\n{\"table\":\"%s\",\"path\":\"%s\",\"secret\":%d,\"help\":\"%s\"", bFirst ? "" : ",",
				apTab[t]->pcName ? apTab[t]->pcName : "", c->pcPath, (c->Flags & scpiCF_SECRET) != 0, c->pcHelp ? c->pcHelp : "");
			if (c->pfSet) { vJ(&j, ",\"set\":"); vJsonPar(&j, c->psSet, c->nSet); }
			if (c->pfQry) { vJ(&j, ",\"query\":"); vJsonPar(&j, c->psQry, c->nQry); }
			vJ(&j, "}");
			Total += pfWrite(b, j.k, pvUd);
			bFirst = false;
		}
	Total += pfWrite("\n]\n", 3, pvUd);
	return Total;
}

// A program message of the line uses a scpiCF_SECRET header (set or query form). The line is not changed: callers that
// echo or log a line ask first and write "<secret>" instead (testbed SEC-1).
bool bScpiLineSecret(const char * pcLine) {
	const char * p = pcLine;
	while (p && *p) {
		while (*p == ' ' || *p == '\t' || *p == ';') ++p;
		char Hdr[64];
		int n = 0;
		while (*p && *p != ' ' && *p != '\t' && *p != '?' && *p != ';' && n < (int) sizeof(Hdr) - 1) Hdr[n++] = *p++;
		Hdr[n] = 0;
		if (n) {
			const scpi_cmd_t * c = psFind(Hdr, *p == '?');
			if (c == NULL) c = psFind(Hdr, *p != '?');	// either form: a malformed secret line is still secret
			if (c && (c->Flags & scpiCF_SECRET)) return true;
		}
		int q = 0;
		while (*p && (q || *p != ';')) { if (*p == '"' || *p == '\'') q = q ? 0 : *p; ++p; }
	}
	return false;
}
