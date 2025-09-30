import csv
# 入力CSVと出力CSVのファイル名
input_file = "./margin_15km_ver2.csv" # 編集する
output_file = "./output.csv" # 編集する

# 対象カラム名
target_columns = ["speed"]

with open(input_file, newline="", encoding="utf-8") as infile, \
     open(output_file, "w", newline="", encoding="utf-8") as outfile:

    reader = csv.DictReader(infile)
    writer = csv.DictWriter(outfile, fieldnames=reader.fieldnames)

    writer.writeheader()
    for row in reader:
        for col in target_columns:
            if row[col] == "9.72222222":
                row[col] = "4.17" # 編集する
        writer.writerow(row)