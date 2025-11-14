import xlrd
import xlwt

# 打开原始 Excel 文件
workbook = xlrd.open_workbook('01_表情参数_07_22.xls')

# 创建新工作簿
new_workbook = xlwt.Workbook()

# 遍历每个工作表
for sheet_name in workbook.sheet_names():
    sheet = workbook.sheet_by_name(sheet_name)

    # 创建新工作表
    new_sheet = new_workbook.add_sheet(sheet_name)

    # 复制表头（第一行）
    for col_idx in range(sheet.ncols):
        new_sheet.write(0, col_idx, sheet.cell_value(0, col_idx))

    # 查找 min 和 max 列
    min_col = None
    max_col = None
    for col_idx in range(sheet.ncols):
        col_name = sheet.cell_value(0, col_idx).lower()
        if "min" in col_name:
            min_col = col_idx
        elif "max" in col_name:
            max_col = col_idx

    if min_col is None or max_col is None:
        print(f"警告：工作表 {sheet_name} 缺少 min 或 max 列，跳过该表")
        continue

    # 遍历每一行数据（从第二行开始）
    for row_idx in range(1, sheet.nrows):  # 跳过标题行
        for col_idx in range(sheet.ncols):
            cell_value = sheet.cell_value(row_idx, col_idx)

            # 如果是第一列 ID，直接复制
            if col_idx == 0:
                new_sheet.write(row_idx, col_idx, cell_value)
                continue

            # 如果是 min 或 max 列，直接复制
            if col_idx == min_col or col_idx == max_col:
                new_sheet.write(row_idx, col_idx, cell_value)
                continue

            try:
                val = float(cell_value)
                cell_min = float(sheet.cell_value(row_idx, min_col))
                cell_max = float(sheet.cell_value(row_idx, max_col))

                # 限幅处理
                if val > cell_max:
                    adjusted_val = cell_max
                elif val < cell_min:
                    adjusted_val = cell_min
                else:
                    adjusted_val = val

                new_sheet.write(row_idx, col_idx, adjusted_val)

            except:
                # 非数字值直接复制
                new_sheet.write(row_idx, col_idx, cell_value)

# 保存新文件
new_workbook.save('adjusted2_01_表情参数_07_22.xls')