#include "cpu_common.h"

#include <inttypes.h>
#include <stdlib.h>

/*
 * 文件分两部分：前半部分是处理器本身；后半部分是流水线 CPI 估算，我自己拓展的。
 *
 *   Y86_STATS=1 ./cpu < prog.yo 如果要打印流水线 CPI 估算结果到标准错误，需要配置这个环境变量
 *
 * 第一部分：处理器
 * 由指令的字节布局出发：[icode:ifun][rA:rB][valC]
 */

typedef struct {
    int max_ifun;  //功能码 ifun 的最大允许值
    int rA, rB;   //1就代表要用这个寄存器
    int valC;     //指令是否带 8 字节常数
} Format;

static const Format FORMAT[] = {
    [I_HALT]   = {0, 0, 0, 0},
    [I_NOP]    = {0, 0, 0, 0},
    [I_RRMOVQ] = {6, 1, 1, 0}, //0 为rrmovq，1~6 为cmovXX 
    [I_IRMOVQ] = {0, 0, 1, 1},
    [I_RMMOVQ] = {0, 1, 0, 1}, 
    [I_MRMOVQ] = {0, 1, 0, 1},
    [I_ALU]    = {3, 1, 1, 0}, 
    [I_JXX]    = {6, 0, 0, 1}, 
    [I_CALL]   = {0, 0, 0, 1},
    [I_RET]    = {0, 0, 0, 0},
    [I_PUSHQ]  = {0, 1, 0, 0},
    [I_POPQ]   = {0, 1, 0, 0},
};
enum { ALU_ADD, ALU_SUB, ALU_AND, ALU_XOR };
static int sign(uint64_t x)
{
    return (int)(x >> 63);
}

//我的思路是：把所有内容写成模块化，直接说明对于不同的指令访存要如何进行。
//下面包含了rA，rB，valC，valP的信号来源（目标）函数。然后在decode阶段直接调用这些函数即可。
/* srcA：valA来自哪个寄存器。 */
static int src_a(const CPU *cpu)
{
    switch (cpu->icode) {
    case I_RRMOVQ:
    case I_RMMOVQ:
    case I_ALU:
    case I_PUSHQ:
        return cpu->rA;
    case I_POPQ:
    case I_RET:
        return RSP;
    default:
        return RNONE;
    }
}

/* srcB：valB来自哪个寄存器。 */
static int src_b(const CPU *cpu)
{
    switch (cpu->icode) {
    case I_RMMOVQ:
    case I_MRMOVQ:
    case I_ALU:
        return cpu->rB;
    case I_PUSHQ:
    case I_POPQ:
    case I_CALL:
    case I_RET:
        return RSP;
    default:
        return RNONE;
    }
}

/* dstE：ALU 结果 valE 写入哪个寄存器。*/
static int dst_e(const CPU *cpu)
{
    switch (cpu->icode) {
    case I_RRMOVQ:
        return cpu->cnd ? cpu->rB : RNONE;
    case I_IRMOVQ:
    case I_ALU:
        return cpu->rB;
    case I_PUSHQ:
    case I_POPQ:
    case I_CALL:
    case I_RET:
        return RSP;
    default:
        return RNONE;   //条件不成立的rmmovq这类就不写了
    }
}

/* dstM从内存读出的 valM 写入哪个寄存器*/
static int dst_m(const CPU *cpu)
{
    switch (cpu->icode) {
    case I_MRMOVQ:
    case I_POPQ:
        return cpu->rA;
    default:
        return RNONE;    //只有上述两个指令是从内存读出
    }
}

/* 扩展功能的入口（实现在第二部分） */
static void on_executed(const CPU *cpu); /* 每条指令的执行阶段结束之后 */
static void on_stop(const CPU *cpu);     /* 停机的那一刻（HLT、ADR 或 INS） */

/*按格式表从 PC 处切出指令的各个字段，并算出下一条指令的地址 valP。三种停机情况都在这里立即返回，主循环随后跳过本条指令的其余阶段， */
static void fetch_instruction(CPU *cpu)
{
    uint64_t byte0 = read_mem(cpu, cpu->pc, 1);
    if (cpu->stat != AOK) return;
    cpu->icode = (int)(byte0 >> 4);
    cpu->ifun = (int)(byte0 & 15);
//判断越界
    if (cpu->icode > I_POPQ || cpu->ifun > FORMAT[cpu->icode].max_ifun) {
        cpu->stat = INS;
        return;
    }
//是否命令停止
    if (cpu->icode == I_HALT) {
        cpu->stat = HLT;
        return;
    }
//取格式表（前面定义的那个）
    const Format *format = &FORMAT[cpu->icode];
    cpu->rA = cpu->rB = RNONE; /* 没有寄存器字节的指令：不涉及任何寄存器 */
    cpu->valC = 0;
    cpu->valP = cpu->pc + 1;   /* valP 兼作取指游标，始终指向下一个未读字节 */
    /* 寄存器字节：高 4 位是 rA，低 4 位是 rB。然后用是否涉及来判断是否合法：
    只要有真实寄存器存在，指令就带1字节寄存器字节，格式真实的字段还不能是RNONE*/
    if (format->rA || format->rB) {
        uint64_t regids = read_mem(cpu, cpu->valP, 1);
        if (cpu->stat != AOK) return;
        cpu->rA = (int)(regids >> 4);
        cpu->rB = (int)(regids & 15);
        if ((format->rA && cpu->rA == RNONE) || (format->rB && cpu->rB == RNONE)) {
            cpu->stat = INS;
            return;
        }
        cpu->valP+=1;
    }
    /* 常数读取 */
    if (format->valC) {
        cpu->valC=read_mem(cpu,cpu->valP,8);
        if (cpu->stat!= AOK) return;
        cpu->valP+=8;
    }
}
/* 取指*/
void fetch(CPU *cpu)
{
    fetch_instruction(cpu);
    if (cpu->stat != AOK) on_stop(cpu);
}

/*
 * 译码：读出两个源寄存器的值。
 */
void decode(CPU *cpu)
{
    cpu->valA = cpu->reg[src_a(cpu)];
    cpu->valB = cpu->reg[src_b(cpu)];  //根据cpu_common.h定义写的
}

/*
 * 执行：ALU 算出 valE；OPq 更新条件码；cmovXX/jXX 根据条件码算出 cnd。
 * 全部使用 uint64_t 运算：溢出时按 2^64 回绕，位模式与补码运算完全一致，
 * 并且避开了 C 语言中有符号溢出的未定义行为。
 */
void execute(CPU *cpu)
{
    uint64_t a=cpu->valA, b=cpu->valB, e = 0;
    cpu->cnd=0;
    switch(cpu->icode) {
    case I_ALU:
        cpu->of=0; /* 只有加减法可能溢出 */
        switch(cpu->ifun) {
        case ALU_ADD:
            e=b+a;
            /* 两个加数同号，结果却变号。那OF就会是1了 */
            cpu->of=sign(a)==sign(b)&&sign(e)!= sign(b);
            break;
        case ALU_SUB:
            e=b-a; 
            /* 被减数与减数异号，结果却与被减数异号。那OF也会是1 */
            cpu->of=sign(a)!=sign(b)&&sign(e)!=sign(b);
            break;
        case ALU_AND:
            e=b&a;
            break;
        case ALU_XOR:
            e=b^a;
            break;
        }
        //是否为0
        cpu->zf=e==0;
        //符号判断
        cpu->sf=sign(e);
        break;
    case I_RRMOVQ:
        e=a;
        cpu->cnd=check_cond(cpu,cpu->ifun); /* 看看条件是否成立（按照条件码来），决定写回阶段是否真的传送 */
        break;
    case I_JXX:   //不算val_E，jXX不需要ALU的结果，只根据条件决定下一条数据去哪。
        cpu->cnd=check_cond(cpu,cpu->ifun); /* 决定 update_pc 是否跳转 */
        break;
    case I_IRMOVQ:
        e=cpu->valC;
        break;
    case I_RMMOVQ:
    case I_MRMOVQ:
        e=b+cpu->valC;
        break;
    case I_PUSHQ:
    case I_CALL:
        e=b-8; 
        break;
    case I_POPQ:
    case I_RET:
        e=b+8; 
        break;
    }
    cpu->valE = e;
    on_executed(cpu);
}

/*
 * 访存：写内存，或把内存读到 valM。
 * 地址越界由 read_mem/write_mem 处理：置 ADR，读返回 0，写被丢弃。
 * 此时主循环仍会执行 write_back（例如 pushq 越界后 %rsp 照样减 8），然后跳过 update_pc 停机。
 */
void memory_stage(CPU *cpu)
{
    /* 弹栈读的是旧栈顶valA（最开始src_a的结果）；其余指令（含压栈）访问的都是 ALU 算出的 valE。 */
    uint64_t addr=(cpu->icode==I_POPQ || cpu->icode==I_RET) ? cpu->valA:cpu->valE;
    cpu->valM = 0;
    switch (cpu->icode) {
    case I_RMMOVQ:
    case I_PUSHQ:
        write_mem(cpu,addr,8,cpu->valA);  //检查在内部
        break;
    case I_CALL:
        write_mem(cpu,addr,8,cpu->valP); //返回地址 = 下一条指令，所以写P 
        break;
    case I_MRMOVQ:
    case I_POPQ:
    case I_RET:
        cpu->valM=read_mem(cpu, addr, 8);
        break;
    }
    if (cpu->stat!=AOK) on_stop(cpu);  //出问题就统计，统计啥我后面说
}

/*
 * 写回：valE 写入 dstE，valM 写入 dstM，一定先写 valE 再写 valM：popq %rsp 时两个目的寄存器都是 %rsp，
 * 我们需要让后写的内存值覆盖掉加 8 后的栈指针，使得pop出来的东西是栈顶存的东西而不是它本身。
 */
void write_back(CPU *cpu)
{
    int dstE = dst_e(cpu), dstM = dst_m(cpu);
    if (dstE!=RNONE) cpu->reg[dstE]=cpu->valE;
    if (dstM!=RNONE) cpu->reg[dstM]=cpu->valM;
}

/*
 * 更新 PC：call 去目标地址，jXX 条件成立去目标地址，ret 去弹出的返回地址，其余顺序执行。
 */
void update_pc(CPU *cpu)
{
    switch (cpu->icode) {
    case I_CALL:
        cpu->pc = cpu->valC;
        break;
    case I_JXX:
        cpu->pc = cpu->cnd ? cpu->valC : cpu->valP;
        break;
    case I_RET:
        cpu->pc = cpu->valM;
        break;
    default:
        cpu->pc = cpu->valP;
        break;
    }
}

/* ======================================================================
 * 第二部分：扩展功能——流水线 CPI 估算
 * 我自己阅读理解了课本后面部分PIPE处理器的内容。课本的 PIPE 处理器把一条指令拆成五级、同时处理多条指令。理想情况下每个周期完成一条指令，但有三种情况必须插入气泡（空周期）等待：
 * 1.加载/使用冒险（1bubble）：上一条指令从内存加载到某寄存器（mrmovq/popq），
 * 但在流水线中本条指令译码时就要读它。这个值要到上一条的访存阶段结束才有，
 * 转发来不及，只能让本条指令多等一个周期。
 * 2.分支预测错误（2bubbles）：PIPE 预测条件跳转默认总是跳转，因此我们要到执行阶段才知道
 * 该不该跳。预测错时，已经取进来的两条指令作废。需要赶快用bubble填上
 * 3.ret（3bubbles）：返回地址要到 ret 的访存阶段结束才从栈里读出来，
 * 在此之前不知道由于我们不知道下一条指令在哪，取指要空等三个周期。
 *
 * 但是很显然，这三类事件在顺序执行时就能数出来，于是我们可以估算同一程序在流水线上的周期数。
 * 根据课本知识可以得到
 *     周期数 ≈ 指令数+加载/使用次数+预测错误次数×2+ret次数*3
 *     CPI = 周期数/指令数               
 * 顺序处理器的 CPI 恒为 1，但显然流水线的 CPI 略大于 1，
 * 因此我拓展了个小程序来计算这个，具体函数的引用已经包含在前面了。
 * 注意，我引入了需要环境变量设置，避免自动测试时输出干扰，本功能只用于展示！！！
 * ====================================================================== */

/* 走到执行阶段的指令数，还有加载使用冒险/分支预测错误/ret指令次数 */
static struct { uint64_t executed,load_use,mispredict,ret; } count;

/* 用loaded记录上一条指令从内存加载到的寄存器（上一条指令的的dstM），用来判断加载/使用冒险。 */
static int loaded = RNONE;   
/* 每条指令的执行阶段结束之后：此时icode和cnd都已确定，判断所需的信息齐全。 */
static void on_executed(const CPU *cpu)
{
    count.executed++;
    if (loaded != RNONE && (loaded == src_a(cpu) || loaded == src_b(cpu)))  //如果加载了，且要读的刚好是上一条加载的
        count.load_use++;
    if (cpu->icode == I_JXX && !cpu->cnd) 
        count.mispredict++;   //关注错误预测
    if (cpu->icode == I_RET)   //错误返回
        count.ret++;
    loaded = dst_m(cpu);
}

/* 停机的那一刻：如果已经设置了环境变量 Y86_STATS，把估算结果打印到标准错误。 */
static void on_stop(const CPU *cpu)
{
    const char *enabled = getenv("Y86_STATS");
    if (!enabled || !*enabled) return; /* 未设置则关闭 */
    /* halt 在取指阶段就停机，没有走到执行阶段，但它也是一条指令。 */
    uint64_t instructions = count.executed + (cpu->stat == HLT);
    uint64_t bubbles = count.load_use + 2 * count.mispredict + 3 * count.ret;
//用错误流输出，中断了也可以输出。
    fprintf(stderr, "[Y86] Pipeline CPI estimate (PIPE)\n");
    fprintf(stderr, "%5" PRIu64 "instructions\n", instructions);
    fprintf(stderr, "%5" PRIu64 "load/use hazards\n", count.load_use);
    fprintf(stderr, "%5" PRIu64 "branch mispredictions\n", count.mispredict);
    fprintf(stderr, "%5" PRIu64 "ret instructions\n", count.ret);
    if (instructions == 0) return;
    fprintf(stderr, "  Cycles ≈ %" PRIu64 " + %" PRIu64 " = %" PRIu64 ", CPI ≈ %.2f\n",
            instructions, bubbles, instructions + bubbles,
            (double)(instructions + bubbles) / (double)instructions);
}
